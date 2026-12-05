# The Conquest core (core B, open props, 5 Dec)

Spark (4 Dec): props and motors alone in the middle, the electronics at the back balanced by the front lidar, carbon arms. Spark (5 Dec): one Tianmu FS3 solid-state lidar at the front (180 x 135 deg) in place of the L2; the pack between the props or under, whichever tests best; side bumpers. Spark (5 Dec call): "let's just not do the fucking prop guards and just fully space them out more": open props, no ducts, rings or guards; the tip-to-tip gap a parameter. Spark is deciding between a 105 mm and a 30 mm gap (on hold); the side bumpers are becoming swing arms on wheels (the bumper worker's points not landed yet).

Frame: x nose, y left, z up, prop plane z 0, the thrust centre the origin (V2's). Tags: C drawn, M measured on a mesh, E estimate, F frame model, P published. Scripts: `geom.py` (shared numbers; `CB_GAP` sets the gap), `design.py` (the drawing, the balance, the assembly, the hard points, the solid checks), `frame_open.py` (the frame model's checks), `fs3_field.py` (the lidar's field). Results in `results/`. The ducted study (superseded 5 Dec) is kept as research: `geom_ducted.py`, `aero.py`, `structure.py`, `pack_place.py` and their results.

Run: `CB_GAP=<mm> nice -n 10 python3 -m duet.conquest.core_b.design` (then `frame_open`, `fs3_field`, and `design` once more so hardpoints.json carries the frame's indices).

## Summary

- **Gap 105 mm tip to tip** (0.413 D), square X, motors at +-179.5, span 613 x 613 mm (C).
- Interaction loss 0.92 % at equal power (E, band 0.41 to 1.71; duet/conquest/spacing/spacing.json, published hover tests). aero.py's open-prop numbers are not used (spacing.json found them far too low).
- Mass 2144.0 g (C/E): props 364, core 445, pack 475, electronics 267, sensors 205, pods 212, carbon 177.
- CG (-0.00, -0.01, -22.83) pack in, (-0.00, -0.02, -19.65) pack out: 0.01 / 0.02 mm off the thrust axis (C/E, rule 3 mm).
- Hover 10.08 min (E; V2 8.68 at 2353.9 g), the arms' blockage 2.29 % and the interaction loss in the thrust factor 1.0329.
- Lidar: box centre x 289.5, its optical centre ahead of the front tips; field blocked 0.0 % by the drone (M on C, the bumper shells not in this assembly).
- Frame (F): strength indices flight 0.176, bumper 0.427, ground 0.173 (limits 0.5), handling 0.232 (limit 1.0). Modes: lidar pod 102.3 Hz, cameras 158.7, back pod 102.3, FC deck 178.7 (rule 100); motors 84.7 Hz (DEFAULT: outside the 1P band 61.5 to 201.2: not met, open item); side frames 61.3 Hz.
- Printed 22 files, 640 g PCTG; carbon 177 g. Solid check: not run at this gap yet (the gap is on hold).

## The gap: 105 mm or 30 mm (Spark deciding)

The same core redrawn at each gap (`CB_GAP`), balanced, frame-checked (C, E, F):

| | gap 30 | gap 105 |
|---|---|---|
| span (C) | 538.0 | 613.0 |
| interaction loss, % (E) | 4.13 | 0.92 |
| mass, g (C/E) | 2129.2 | 2144.0 |
| hover, min (E) | 9.74 | 10.08 |
| motor mode, Hz (F) | 97.3 | 84.7 |
| lidar pod, Hz (F) | 122.7 | 102.3 |
| FC deck, Hz (F) | 97.3 | 178.7 |
| side frame, Hz (F) | 59.4 | 61.3 |
| worst strength index (F) | 0.39 | 0.427 |

The wider frame adds only 15 g as drawn (C/E, all of it carbon: longer arms, braces and spines), not spacing.json's 167 g per-mm estimate: the side frames, the lidar and the electronics sit just outside the discs at either gap, so they move out without growing. So 105 hovers longer (less interaction loss for 15 g) and keeps the lidar pod and FC deck over 100 Hz; 30 is 75 mm smaller across, its FC deck drops just under 100 Hz and its motor mode is higher. spacing.json's own optimum by hover time is a 29.2 mm gap (4.19 % loss, E); the 105 mm pick is its 1 % loss rule. Spacing out also cuts the thrust ripple (spacing NOTES S1), which helps vibration.

## 1. Layout

- **Open props on a square X**, V2's SunnySky X2216 880KV motors, 1045 props and motor plates (C). The frame keeps out of the wash: no printed part or 6 x 4 tube within the discs + 10 mm in plan; only the arms, their braces (straight under the arms, in their shadow) and 3 mm rods are under the discs. The spines, side tubes and pod braces run along x = 0 and y = 0, in the gaps between the discs.
- **The pack upright in the middle** (V2's Zeee 4S 5200, 138 tall), in a tower of three printed collars on four 6 x 4 tubes that run from the low collar up to the cap; the power deck (4-in-1 ESC board, FC, UBEC, RX) on the cap. It swaps straight down. Pack under (flat along x) was weighed: both clear the discs at any gap; upright is lighter and lower (DEFAULT; alternative: under on V2's carrier, `pack_place` in the assembly summary).
- **FS3 front** on the front pod, its optical centre 5 mm ahead of the front tips so the 180 deg field has the props behind it; **electronics back** (Pi 5 + MAX9296 GMSL HAT, 12 V buck for the FS3's 7 W, flow sensor) on the back pod, moved fore and aft by the balance (secant steps to x CG 0); the pack is on the axis, so pack out holds too. HSMT to FAKRA Z coax along the spines (25 g, E).
- **Side frames** for the bumpers: a planar 6 x 4 frame each side (6 printed nodes, 9 tubes) outside the discs, held by three 6 x 4 tubes along x = 0 into the collars and 3 mm rods from its low end nodes to the near motor pods.

## 2. Structure (frame_open.py, F)

Cases: flight 13 N a motor tilted 0 / 25 deg in 8 headings with yaw, the studs' preloads on; the side bumper studs each at its peak (the bumper's file), all four of a side together, the anti-tilt bar either way; ground mode (the drone's weight x 3 up through the low anchors, one side and both: a DEFAULT placeholder until the swing arms' points land); 50 N handling at any outer node; free-free modes. Masses at their real places (the lidar ahead of its pod, the motors over theirs).

Options tried on the same model (gap 105, modes in Hz, F):

| option | motors | lidar pod | back pod | FC deck | note |
|---|---|---|---|---|---|
| single 6 x 4 arms, 3 mm tower rods, no braces | 25 | 31 | 31 | | arms bounce: 6 mm tip travel at 13 N |
| + 3 mm arm braces + 3 mm pod braces | 58 | 86 | 86 | | the core rocks on the 3 mm tower |
| + 6 x 4 tower tubes | 86 | 86 | 86 | 186 | |
| + 6 x 4 pod braces | 93 | 101 | 101 | 195 | lidar mass at the pod node (too kind) |
| lidar at its real place, 3 mm arm braces | 80 | 80 | 96 | 178 | the 3 mm arm braces buckle at 50 N handling (1.55) |
| 6 x 4 arm braces | 82 | 82 | 98 | 179 | |
| **6 x 4 arm braces, pod braces splayed (pick)** | 85 | 102 | 102 | 179 | |
| splayed pod braces as 3 mm | 84 | 84 | 88 | 178 | |
| side high rods to the top collar | no change | | | | the side frames' sway is about y; rods along y cannot hold it |

Pick (DEFAULT): 6 x 4 arms with a 6 x 4 brace under each from the low collar (core A's a5, V2's arm with a tube below); 4 x 6 x 4 tower tubes through the collars; two 6 x 4 spines a pod (z -47 and +3) and two 6 x 4 braces from the low collar, splayed to +-22 there (less where a smaller gap's corridor needs it, `pod_brace_y`); 3 mm pod rods to the near motors. Alternative: 3 mm braces (lighter, the lidar pod under 100 Hz and the arm braces buckle in handling).

Carbon lengths (each over the 33 mm break-even): arm 205, arm brace 202, pod brace 203, pod brace 210, spine 213, spine 224. The tower tubes run 141 mm through the collars (one piece each).

## 3. Side bumper anchors (hardpoints.json)

16 ball studs, the bumper's eight a side (duet/conquest/side_bumper/hardpoints_needed.json, 08:11): the inner four on the side frames' end nodes, the outer four on the mid nodes 12 to each side of x 0, each an M3 ball stud in a heat-set insert at the face of a Ø14 boss 18 out from its node along the bumper's line of action. Clear of the discs by 30.0 mm in plan (C). Frame index at each stud's peak (limit 0.5): inner upper front 0.221, inner upper rear 0.233, inner lower front 0.181, inner lower rear 0.182, outer upper front 0.193, outer upper rear 0.193, outer lower front 0.2, outer lower rear 0.2 (left; the right mirrors). Spark has since made the bumpers swing arms on wheels (pivots and shock anchors, the drone's weight on the wheels in ground mode): the bumper worker writes those points; they go on the same side frames.

## Research (data, not instructions)

- Prop spacing: duet/conquest/spacing/NOTES.md (Zhou et al. 2017, Lee et al. 2021, Comunian et al. 2026, Intaratep et al. 2016, Shukla and Komerath 2018): loss A exp(-g / lam) per neighbour, A 3.5 %, lam 0.20 D (E).
- Shukla and Komerath 2018, Drones 2(4):43; Brazinskas, Prior and Scanlan 2016, Aerospace 3(4):32; Zhou, Ning and Hu 2021 (ISPIV): close spacing shakes more before it costs thrust.
- Tianmu FS3: 180 x 135 deg, <= 160 g, < 7 W at 9 to 16 V, HSMT / GMSL out (Tianmu's spec sheet, E until measured; the body is a placeholder box until Tianmu's drawing). Waveshare MAX9296 GMSL HAT 41 g (E).
- Arm bracing: core A's comparison (duet/conquest/core/results/compare.json): a tube under the arm lifts the pods' first mode from about 60 to 150 to 220 Hz; single tubes stay 38 to 63 Hz.

## Open items

- The gap: on hold (105 or 30 mm). One number: `CB_GAP`.
- The swing-arm bumper's pivots and shock anchors (ground mode loads): build in when the bumper's file lands; the ground case here is a placeholder (weight x 3).
- Motor mode 84.7 Hz sits inside the 1P band (DEFAULT rule, not a hard rule): the core rocks on its printed collars. Next: a printed or carbon plate tying the low and mid collars, or soft motor mounts; a smaller gap shortens the arms and lifts it.
- Side frames sway about y at 61.3 Hz (no sensor on them; the cameras sit at the still point, 158.7 Hz). The swing arms' anchors will change these frames.
- The FS3 is a placeholder box (no drawing yet); its mounting pattern on the front pod is a placeholder too.
- Pack swap: the box's receiver pushes the pack up 138 into the tower; the XT60 pair needs a floating, guided seat.
