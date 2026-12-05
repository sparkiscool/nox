# Conquest wheel layout, basic shapes (5 Dec night)

The Conquest as a layout only: every part a plain box, cylinder or tube, placed and checked, nothing designed yet. It
replaces the swing-arm side bumper (`../side_bumper/`) on the page. Script `layout.py` (meshes in `meshes/`, pictures in
`pics/`, numbers in `results/layout.json`); `../view.py` turns it into the viewer's Conquest tab.
Run: `nice -n 10 python3 duet/conquest/layout_wheels/layout.py` (about 6 min, nearly all of it the solid checks), then
`python3 duet/conquest/view.py`. Tags: P published, M mesh, C calculated on the drawn shapes, E estimate.

## Result

**The layout closes: nothing but the arms (and the motors on them) sits in any prop's wash, the CG is on the thrust
axis (0.0 mm, C/E), the wheels stay 18.8 mm outside every wash cone (C/E), and the tilt stand gives a level takeoff on
its flat stop and 0 to 12.4 deg nose up for driving (C).** Span 676 x 750 x 227 mm in flight, 790 mm long nose up (C).
Mass 2570 g (C/E; the cage alone about 563 g, E). Every shown mesh is one closed body and reads solid check PASS.

Pictures: `pics/flight.png` (flight pose), `pics/plan.png` (from above, prop discs and the wash keep-out drawn light),
`pics/drive.png` (takeoff level, then drive nose up).

## What is where (frame: x nose, y left, z up, origin the thrust centre on the prop plane)

- **Props:** four open 1045 (D 254) at a 105 mm tip gap (DEFAULT, the spacing pick), motors at x, y = +-179.5, no
  ducts. The pusher prop is left out (DEFAULT; the Conquest Claude's suggestion, not Spark's).
- **Middle:** the electronics box (120 x 90 x 76) round the frame's hub at x -15.
- **Front:** the FS3 lidar, optical centre at x 338: the whole drone, cage nodes included, is 3 mm behind its 180 deg
  view plane (C). It sits in the cage's front opening, guarded only from behind (the field sensor rule).
- **Rear:** the battery (Zeee 4S 5200, 138 x 47 x 48) on the centre line, its x set by the balance (centre x -226.6, C).
- **Wheels:** two plain cylinders, 200 x 36 (DEFAULT), axle at x 200 (20 ahead of the front motors), y +-357, z -75.
  Each is outside the prop discs in plan, its top 25 over the prop plane, so it is also the side bumper beside the props.
- **Wheel stop:** a printed pad 4 thick on the cage band, 4 mm from the wheel's inner face (DEFAULT): a side hit moves
  the wheel 4 mm in, then the pad carries it into the band.
- **Cage:** plain 6 mm carbon tubes on 41 nodes. An eight-sided band round the props, 21.5 mm outside the tips (offset
  148.5 from the motors, so the band runs at x, y = +-328), an upper ring at z 12, a lower ring at z -75 through the
  wheel hubs that rises to -15 at the tail so the nose can tilt up; over each wheel an arc of five nodes tied to the
  band fills the gap between wheel and band.
- **Tilt stand:** a standard servo at the tail (pivot x -312, z -28) swings a two-leg fork, 127 long, with a 40 x 16
  omni wheel at its foot, on the centre line.

## Tilt stand

- **Flat stop (takeoff):** the legs hang straight down and the drone stands level on the two wheels and the omni wheel:
  props parallel to the ground (pitch 0.00 deg, C). 39 % of the weight is on the stand there (C). Stand and omni wheel
  are 73 mm and more outside every wash cone (C).
- **Drive:** the rest of the servo's travel swings the legs back and the tail drops, so the nose rises: 0 to 12.4 deg
  over 0 to 95 deg of servo travel (C). The limit is the tail's ground clearance (10 mm kept, DEFAULT; 11.7 at 95 deg),
  not the servo. The CG stays between the wheels and the omni wheel over the whole range (C).
- **Suggestion (the Conquest Claude's, not Spark's):** land on the flat stop too. The legs are then straight down, so
  a landing loads the pivot and a hard stop in line, not the servo's gears.

## Checks (cheap, on the drawn shapes)

| Check | Value | Tag |
|---|---|---|
| CG off the thrust axis, flight | 0.00 mm (CG z -29.2) | C/E |
| Wash list: bodies inside a prop's wash cone + 10 | none but the arms and motors | C shapes, E wash model |
| Nearest other bodies to a wash cone | cage 11.6, wheel stop 14.9, wheel drive 15.6, frame 17.1, wheel 18.8 | C/E |
| Wheel to its wash cone | 18.8 mm | C/E |
| Wheel at the stop to the prop tip circle, in plan | 28.5 mm (still 14.8 outside the wash) | C/E |
| Wheel to cage | 4.1 mm | C |
| Span, flight | 676 x 750 x 227 mm | C |
| Span, drive (nose up 12.4 deg) | 790 x 750 x 224 mm | C |
| Stand: flat stop / nose-up range | 0.00 deg / 0 to 12.4 deg over 0 to 95 deg of servo | C |
| Battery to stand servo / to electronics | 6.4 / 82.6 mm | C |
| FS3: drone ahead of its view plane | none (3 mm behind) | C |

The wash list projects every body down each prop's keep-out: the disc in plan near the prop plane, the inflow tube
above it and the slipstream below it, whichever is wider, plus the 10 mm margin (core_b's DEFAULT). The wash radius is
`swing.py`'s model (E): r = R / sqrt(w) with w = 1 - z / sqrt(z^2 + R^2), the slipstream widening 0.1 mm per mm below.

## Wheel size (quick estimate, no motor or gearing)

200 x 36 (DEFAULT, E). The diameter puts the wheel's top 25 over the prop plane (it guards the props' sides) and keeps
the lower ring 100 mm off level ground (C). Driving it: 1 m/s is 95 rpm (C); holding the whole 2.57 kg on a 20 deg slope
takes about 0.43 N m a wheel (E). A smaller wheel means less ground clearance or an axle off the lower ring.

## Mass (C/E)

2570 g in all: motors, props and mounts 484 (C/E), arms 26 (C), electronics 266.5 and housing 120 (C/E), FS3 160 (P) and
mount 30 (E), battery 475 (C), frame tubes 72 and cage tubes 235 (C, 25.1 g per m of 6 mm tube), cage nodes 328 (E, 8 g a
node), wheels 180, wheel drives 100, stops 12, stand 82 (E). Full list in `results/layout.json`.

## Open items

- The tyre: Spark asked for foaming TPU wheels; the repo rule keeps TPU to feet, skids and strips. Open question.
- Spark's spring on the stand (his second message) is not drawn.
- Wheel structure, motor and gearing are not designed (layout only).
- The cage is a band round the sides: a cover over or under the discs would sit in the wash, so the top and bottom over
  the props are open. Open question against the full-cage rule.
- Cage mass is an estimate (node grams); no topology, no loads.

## Solid check

Every mesh in `meshes/` reads PASS on `nox/solid_check.py` (`results/layout.json`, `solid_check`). Pitch 0.25 or 0.3
where the grid stays under 60 M cells; the cage (1.49) and the frame (1.28) are checked coarse. Between about 0.35 and
0.9 the check's 0.9 mm erosion reads the faceted edges of a plain box or cylinder as a thin wall (an artifact, seen on
the electronics box, the wheel and the prop disc), and at 0.9 and above the erosion test is vacuous, so for the cage
and the frame only closed, one body and volume are checked.

## Sources

- Prop gap 105 and its published hover tests (their URLs listed there):
  https://github.com/sparkiscool/nox/blob/claude/duet-version-u2vinb/duet/conquest/spacing/NOTES.md
- Motors, props, electronics list, FS3 box, battery, wash margin:
  https://github.com/sparkiscool/nox/blob/claude/duet-version-u2vinb/duet/conquest/core_b/NOTES.md
- Wash model: https://github.com/sparkiscool/nox/blob/claude/duet-version-u2vinb/duet/conquest/side_bumper/swing.py
- Solid check: https://github.com/sparkiscool/nox/blob/claude/duet-version-u2vinb/nox/solid_check.py
