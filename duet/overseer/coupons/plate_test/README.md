# Motor plate crack test (Overseer V2)

Spark 6 Dec, his finding: "the cracking around the motor mounts had to do with how much material is behind the screw that we mount it with and the motor base ... the same arm with less material cracked", then "no not around the screw i meant how long the screw is". So the variable is the material clamped between the screw head and the motor's base: the plate's thickness, with a screw long enough to keep the same thread in the motor. "lets build a motor test mount and multiple plate thicknesses so i can test which one cracks and which ones hold".

Script: `duet/overseer/plate_test.py` (`python3 -m duet.overseer.plate_test` from the repo root rewrites every file here). Numbers: M mesh, C CAD, E estimate, P measured, spec maker data (`nox/dimensions.md` M).

![how it goes together](pics/_assembly.png)

## Which plate is V2 today

- **Design pick (what the V2 assembly flies):** `duet/overseer/topo_runs/plate1/pass5/plate1_print.stl`, the grown pass5 plate (`duet/overseer/topo/pass5/picks.json`, 5 Dec), posed in `overseer_duet_topo.assembly.json` as `duet/overseer/meshes_topo/plate1_topo.stl`; 3.67 g PCTG-CF (M), 3.0 at every screw seat (M). Here: `plate_3G.stl`.
- **Print folder:** `duet/overseer/print/motor_plate_1.stl` (print set of 4 Dec, before the pick) is still the drawn 3.0 plate, 4.19 g. Here: `plate_3S.stl` is that plate exactly, plus its labels.
- The pick's own print file stands on finish bumps: 0 mm2 on the bed, its seat face 0.58 up (M). `plate_3G.stl` has them cut flat (5.1 mm3, M); nothing else changed. Its disc between the eight screw pads also sits 0.5 over the seat plane (2.5 thick under the motor), so that part prints as a short bridge.

## Files

| File | What it tests | Material | g (M) | Size mm (M) | Print min (E) | Solid check | Picture |
|---|---|---|---|---|---|---|---|
| `plate_3S.stl` | today's drawn 3 mm plate (the print folder's motor_plate_1.stl plus its labels): the baseline | PCTG-CF | 4.18 | 41.7 x 41.7 x 3 | 20 | PASS | `pics/plate_3S.png` |
| `plate_4S.stl` | +1 mm under every screw head, M3 x 7: the same 2.2 of thread in the motor, 1 mm more clamped | PCTG-CF | 5.58 | 41.7 x 41.7 x 4 | 24 | PASS | `pics/plate_4S.png` |
| `plate_5S.stl` | +2 mm clamped, M3 x 8 | PCTG-CF | 6.97 | 41.7 x 41.7 x 5 | 29 | PASS | `pics/plate_5S.png` |
| `plate_6S.stl` | +3 mm clamped, M3 x 9 (on the drone 6 mm needs the plate-down option or the HU rods moved, since a 3 mm rise brings HU-RC to 11.82 of the prop band, under 12: NOTES.md, Motor plate thickness) | PCTG-CF | 8.37 | 41.7 x 41.7 x 6 | 33 | PASS | `pics/plate_6S.png` |
| `plate_3G.stl` | today's design pick as it would fly (pass5, grown): does what is on the drone crack | PCTG-CF | 3.67 | 41.6 x 41.6 x 3.3 | 18 | PASS | `pics/plate_3G.png` |
| `mount.stl` | the bench mount: holds a plate exactly as the V2 pod does (four Ø12 bosses on r 21 diagonals, Ruthex M3, nothing else under the plate for 7 mm), on a 68 x 68 x 10 block with a Ø29 window to watch the underside | PCTG | 50.19 | 68 x 68 x 17 | 179 | PASS | `pics/mount.png` |
| `stand_adapter.stl` | the same pod interface on the thrust stand's motor face, so a plate runs at full thrust | PCTG | 29.43 | 50 x 50 x 16 | 108 | PASS | `pics/stand_adapter.png` |

Total 28.8 g PCTG-CF + 79.6 g PCTG, about 6.8 h of printing (E). Print a second set of plates if you want a repeat (about 2 h, 29 g).

The plates are design.py's own `motor_plate_local()` with only `t` changed: the pod interface (four lugs, Ø3.4 holes on r 21 diagonals), the X2216's radial slots (Ø3.4, r 8 to 9.5, its 16 and 19 pairs either way round) and the Ø10 centre bore, exactly as on the drone (C). The same shapes went through the thickness study (`duet/overseer/plate_t.py`, GitHub run 47578462488): every thickness passed drawn. On the drone the extra thickness goes up (the motor rises t - 3, the plate's underside stays on the pod bosses), so the mount's bosses are the same for every plate.

Labels: recessed 0.4 into the underside (the bed face), strokes 0.7, 2.8 tall: the plate code on one side of the bore and the motor screw length on the other (`x7` = M3 x 7). They sit between the lugs, 0.94 clear of any washer wherever it sits on its slot, 1.22 in from the rim, off every boss (C): outside every screw's clamp and the plate's load path. If a crack starts at a label, write that down apart.

The mount's bosses are rigid where the drawn pod's sit on Ø6 ribs, and the grown pods in the pick reach up under more of the plate (M). Bosses-only on a rigid base is the harsher case for the plate: a plate that holds here holds on either pod (C).

## Screws, inserts, torque

The X2216's base threads are M3 x 0.5, 2.8 deep (spec, `nox/dimensions.md` M; not measured). Today's 3 mm plate takes M3 x 6 with one 9 x 0.8 washer: 2.2 in the motor (design.py). Each plate keeps that 2.2: screw = t + 0.8 + 2.2, 0.6 short of the threads' bottom (C on the spec; screw length tolerance about 0.2, E).

| Plate | t | Motor to plate (from below) | In the motor | Plate to mount, one set for all | In the insert | Drone's plate-to-pod screw |
|---|---|---|---|---|---|---|
| 3S | 3 | M3 x 6 + one 9 x 0.8 washer | 2.2 | M3 x 12 + washer | 5.7 | M3 x 8 + washer (4.2 in) |
| 4S | 4 | M3 x 7 + one 9 x 0.8 washer | 2.2 | M3 x 12 + washer | 5.7 | M3 x 10 + washer (5.2 in) |
| 5S | 5 | M3 x 8 + one 9 x 0.8 washer | 2.2 | M3 x 12 + washer | 5.7 | M3 x 10 + washer (4.2 in) |
| 6S | 6 | M3 x 9 + one 9 x 0.8 washer | 2.2 | M3 x 12 + washer | 5.2 | M3 x 12 + washer (5.2 in) |
| 3G | 3 | M3 x 6 + one 9 x 0.8 washer | 2.2 | M3 x 12 + washer | 5.7 | M3 x 8 + washer (4.2 in) |

- M3 x 7 and M3 x 9 are less common lengths. If you cannot get them: 4S takes M3 x 8 with two washers and 6S M3 x 10 with two washers (2.4 in the motor, the thickness study's pick). That keeps the clamp the same; the thread goes up 0.2.
- Measure first (P): run an M3 x 10 into one motor's base by hand until it stops, measure the gap under its head; depth = 10 minus the gap. If it reads under 2.8, stop and say so (the lengths move).
- The mount's insert holes run 10.5 deep (Ø4.0 x 6.7, then Ø3.4), so one set of 4 x M3 x 12 + washers holds every plate and the plates swap with the same screws. The drone's own lengths fit too.
- Stand adapter to the stand: 4 x M3 x 8 + washers from inside the arm's channel through the face's diagonal slots (r 10, inside the 19 x 19 range) into the adapter's back inserts: 3 face + 0.8 washer, 4.2 in the insert. Line the adapter's edges up with the face's 50 x 50 edges: then the plate's axis is the thrust line.
- Inserts: 12 Ruthex M3 (Ø4.0 x 5.7): 4 in the mount's bosses, 4 in the adapter's bosses (from the top), 4 in the adapter's back (from the back face). Flush, square.
- Buy or check: 4 each of M3 x 6, 7, 8, 9 (socket head); 4 x M3 x 12; 4 x M3 x 8; 16 x M3 9 x 0.8 washers; 12 Ruthex M3; 4 x M5 bolts if the mount goes on a bench.
- Torque (E: no maker number in the repo): motor screws 0.5 N m to assemble, the ladder below stops at 0.8 N m (2.2 of thread in the motor's aluminium base strips at about 1 N m, E); plate to mount and adapter to stand 0.5 N m (a Ruthex M3 spins in PCTG well above that, E). Dry, no threadlocker, so a turned screw shows.

## Print

- Plates: PCTG-CF, hardened nozzle. Import as saved: underside down, the labels on the bed (they print as gaps in the first layers), do not re-orient. 6 walls, 100 %, 5 top / 5 bottom, 0.16 mm layers, no supports, no brim (bed contact 3S 1069, 4S 1073, 5S 1068, 6S 1068, 3G 648 mm2, M). 3G: its disc between the pads bridges 0.5 over the bed; no supports under it.
- Mount: PCTG, floor down as saved, 6 walls, 100 %, 5 top / 5 bottom, 0.2 mm layers, no supports needed, no brim (bed contact 3856 mm2, M). Solid so it is never the part that breaks.
- Stand adapter: PCTG, back face down as saved, 6 walls, 100 %, 0.2 mm layers, no supports (the four Ø4 insert holes in the back bridge over at 6.7), no brim (bed contact 2364 mm2, M).
- Every file: `nox/solid_check.py` PASS on the exact STL (table above); `nox/print_orient.py`: the saved face has the most bed contact, except the labelled plates, whose top face has the labels' 23 mm2 more (the underside stays down so the labels read from below and keep off the motor's seat).

## Test procedure

1. Measure one motor's thread depth (above). Clamp the mount in a vise by its floor, or bolt it down.
2. Per plate: on the bench, bolt the motor to the plate with that plate's screws + washers (table), 0.5 N m, and draw a paint line across each head and the washer. Set the plate on the mount's bosses, 4 x M3 x 12 + washers, 0.5 N m.
3. Torque ladder: take the motor screws to 0.6, 0.7, 0.8 N m. After each step look through the window and round the motor base with a light and a loupe: white stress marks or a crack from a slot end, the washer sinking in, the lug roots, the bore.
4. Side load: hook a luggage scale round the bell's top and pull sideways, toward a boss, then between two bosses: 10 N steps to 60 N, look after each. To find where it breaks, go on in 20 N steps until something cracks (a spare motor for this: past about 60 N the bearings take it too, E).
5. Thrust: plates that held go on the stand adapter (prop pulling the motor away from the face, as on the drone, where thrust lifts the plate off the bosses onto its four screws): 5 min at hover, 3 x 1 min at full throttle. Then check the paint lines (a turned screw lost its clamp), the breakaway torque, and look again.
6. A plate holds when nothing whitens or cracks and every paint line is unmoved after all steps. The thinnest plate that holds is the answer.

Record one row a plate (copy into the chat or a sheet) and one photo a step, `<code>_<step>.jpg`:

| Plate | Screws used | Thread depth (P) | First mark at torque | Side load at first mark / crack | Where | Paint lines after thrust | Breakaway N m | Holds? |
|---|---|---|---|---|---|---|---|---|
| 3S | M3 x 6 | | | | | | | |
| 4S | M3 x 7 | | | | | | | |
| 5S | M3 x 8 | | | | | | | |
| 6S | M3 x 9 | | | | | | | |
| 3G | M3 x 6 | | | | | | | |

## Laptop slicing session

```
Print and slicing session (opus, medium, computer control on the laptop). In the nox clone: git pull on main, then git fetch origin claude/duet-version-u2vinb && git checkout FETCH_HEAD -- duet/overseer/coupons/plate_test (the files only; stay on main).
Part: Overseer V2 motor plate crack test, files duet/overseer/coupons/plate_test/ (every file solid_check PASS): PCTG-CF plates plate_3S.stl (4.18 g, 41.7 x 41.7 x 3 mm), plate_4S.stl (5.58 g, 41.7 x 41.7 x 4 mm), plate_5S.stl (6.97 g, 41.7 x 41.7 x 5 mm), plate_6S.stl (8.37 g, 41.7 x 41.7 x 6 mm), plate_3G.stl (3.67 g, 41.6 x 41.6 x 3.3 mm); PCTG mount.stl (50.2 g, 68 x 68 x 17 mm) and stand_adapter.stl (29.4 g, 50 x 50 x 16 mm).
Bambu Studio, A1 mini. Plate 1, PCTG-CF with the hardened nozzle: the five plates, each imported as saved (underside down, the recessed labels on the bed, do not re-orient), no supports, no brim, 6 walls, 100 % infill, 5 top / 5 bottom, 0.16 mm layers. Plate 2, PCTG: mount.stl and stand_adapter.stl as saved (flat face down, do not re-orient), tree(auto) supports 30 deg global (should make none), 6 walls, 100 % infill, 5 top / 5 bottom, 0.2 mm layers, no brim.
Ctrl+R slice; report time, filament g, support g per plate (over ~25 % of a part's mass: stop and tell Spark). Check the labels show as gaps in the plates' first layers (3S x6, 4S x7, 5S x8, 6S x9), the slots, bores and insert holes stay free of support, and 3G's disc between its pads bridges with nothing under it.
Send to the A1 mini only after Spark says go. Then one row at the top of nox/print-log.md (State PRINTING), commit, push.
```
