# Overseer V2 softer feet: print files (6 Dec)

Spark (6 Dec): "I think the current tpu feet seems too stiff wouldn't making those softer be better", "I mainly just don't want the drone to crack at the nodes", and "get a few options ready for printing". Why these feet, the scan and the gates: `duet/overseer/TPU_V2.md` section 10; the ranking: `duet/results/tpu2/soft/summary.json`. Made by `duet/overseer/tpu2_soft_print.py`; every STL here, modifiers included, reads PASS on `nox/solid_check.py` (16 of 16). Nothing has gone to a printer. Tags: C drawn, E estimate, F frame model, M mesh.

## The options

Node use is the worst node or joint utilisation over the 30 cm landings (F; 1.0 cracks; lower is better). Safe height is the highest landing before a node or joint reaches 1.0 (F). Y01 is the 5 Dec feet, for comparison (not printed here).

| Option | Feet | Node use at 30 cm (F) | Better than Y01 | Nodes' safe height cm (F) | Bounce cm (F) | Drone g (E) | Gates |
|---|---|---|---|---|---|---|---|
| Y01 (5 Dec, today's pick) | crown 33, 15 % one rate; front corners stop under 16; sides 20 % one rate | 0.793 | 1.00 x | 66.0 | 6.9 | 2283 | all pass |
| **S05** (pick) | all feet 15 % | 0.639 | 1.24 x | 51.3 | 9.5 | 2280 | all pass |
| **S07** (runner-up) | 15 / 15 / 17 % | 0.658 | 1.21 x | 51.0 | 8.2 | 2281 | all pass |
| **S12** (runner-up) | crown 37, 12 / 12 / 15 % | 0.619 | 1.28 x | 37.6 | 11.6 | 2282 | fails safe height under 45 cm |
| **S11** (runner-up) | 12 / 15 / 17 % | 0.622 | 1.27 x | 43.2 | 10.0 | 2279 | fails safe height under 45 cm |

**Print S05 first.** It passes every gate and loads the nodes least of the options that do. The runners-up are there to try if the pick feels too bouncy or too firm; the two with a safe height under 45 cm load the nodes a little less at 30 cm but a lower drop already reaches the nodes' limit.

## Print settings (every TPU file)

- Material: TPU 95A (not foaming TPU), dried 70 C for 8 h. Bambu Studio's TPU 95A profile, about 230 C nozzle, 35 C bed (E, the maker's range).
- Bambu A1 mini, 0.2 mm layers, 1 wall, 3 top and 2 bottom layers, 20 to 30 mm/s, fan low.
- Infill: honeycomb at the file's density below; load each `_modifier.stl` on its part (same origin) at its setting (`solid` = 100 %, the zone under the plate).
- Orientation: import as saved, crown up, the floor on the bed; do not re-orient (the plate's pocket must print upward).
- Supports: none (the base is a 45 deg cone, the pocket is closed over the plate).
- Pause: at the layer whose top is 6.6 mm drop one PCTG plate in, bosses down, flush with the pocket, resume.
- Each foot also needs: 1 PCTG plate (`duet/bumpers/print_v2/overseer/overseer_plate_pctg.stl`, 100 %, top face on the bed, 0.16 mm), 2 M3 x 12 button heads; the node already has its two Ruthex M3.
- Pre-crush each foot 30 times by hand (a flat board, body weight, about half the column) before fitting: printed TPU honeycombs soften over their first crushes, then hold (TPU_V2.md section 3).
- Weigh each foot: within 10 % of its TPU grams below, or the flow is off.

## Files

| Option | File | On nodes (qty) | Slicer | TPU g (E) | Fitted g (E) | Size mm (M) | Solid check | Picture |
|---|---|---|---|---|---|---|---|---|
| S05 | `s05_foot_tpu.stl` | B0, B1, B2, B3, B4, B5, B6, B7 (8) | the part: honeycomb 15 % | 5.379 | 7.713 | 28.0 x 28.0 x 33.0 | PASS | `pics/s05_foot_tpu.png` |
| S05 | `s05_foot_tpu_solid_modifier.stl` | B0, B1, B2, B3, B4, B5, B6, B7 (8) | modifier at 100 % (the zone under the plate) |  |  |  | PASS |  |
| S07 | `s07_foot_tpu.stl` | B0, B2, B3, B4, B6, B7 (6) | the part: honeycomb 15 % | 5.379 | 7.713 | 28.0 x 28.0 x 33.0 | PASS | `pics/s07_foot_tpu.png` |
| S07 | `s07_foot_tpu_solid_modifier.stl` | B0, B2, B3, B4, B6, B7 (6) | modifier at 100 % (the zone under the plate) |  |  |  | PASS |  |
| S07 | `s07_foot_b1_b5_tpu.stl` | B1, B5 (2) | the part: honeycomb 17 % | 5.713 | 8.047 | 28.0 x 28.0 x 33.0 | PASS | `pics/s07_foot_b1_b5_tpu.png` |
| S07 | `s07_foot_b1_b5_tpu_solid_modifier.stl` | B1, B5 (2) | modifier at 100 % (the zone under the plate) |  |  |  | PASS |  |
| S12 | `s12_foot_tpu.stl` | B0, B2, B3, B4, B6, B7 (6) | the part: honeycomb 12 % | 5.439 | 7.773 | 28.0 x 28.0 x 37.0 | PASS | `pics/s12_foot_tpu.png` |
| S12 | `s12_foot_tpu_solid_modifier.stl` | B0, B2, B3, B4, B6, B7 (6) | modifier at 100 % (the zone under the plate) |  |  |  | PASS |  |
| S12 | `s12_foot_b1_b5_tpu.stl` | B1, B5 (2) | the part: honeycomb 15 % | 6.009 | 8.343 | 28.0 x 28.0 x 37.0 | PASS | `pics/s12_foot_b1_b5_tpu.png` |
| S12 | `s12_foot_b1_b5_tpu_solid_modifier.stl` | B1, B5 (2) | modifier at 100 % (the zone under the plate) |  |  |  | PASS |  |
| S11 | `s11_foot_tpu.stl` | B2, B3, B4, B7 (4) | the part: honeycomb 12 % | 4.878 | 7.212 | 28.0 x 28.0 x 33.0 | PASS | `pics/s11_foot_tpu.png` |
| S11 | `s11_foot_tpu_solid_modifier.stl` | B2, B3, B4, B7 (4) | modifier at 100 % (the zone under the plate) |  |  |  | PASS |  |
| S11 | `s11_foot_b0_b6_tpu.stl` | B0, B6 (2) | the part: honeycomb 15 % | 5.379 | 7.713 | 28.0 x 28.0 x 33.0 | PASS | `pics/s11_foot_b0_b6_tpu.png` |
| S11 | `s11_foot_b0_b6_tpu_solid_modifier.stl` | B0, B6 (2) | modifier at 100 % (the zone under the plate) |  |  |  | PASS |  |
| S11 | `s11_foot_b1_b5_tpu.stl` | B1, B5 (2) | the part: honeycomb 17 % | 5.713 | 8.047 | 28.0 x 28.0 x 33.0 | PASS | `pics/s11_foot_b1_b5_tpu.png` |
| S11 | `s11_foot_b1_b5_tpu_solid_modifier.stl` | B1, B5 (2) | modifier at 100 % (the zone under the plate) |  |  |  | PASS |  |

Every foot here is its own mirror (the left and right nodes print from one file; checked to 0.01 mm, M).

## Stance (C, the drawn V2 with each option's columns)

| Option | Ground drop vs today's feet mm | Gap under the lowest part mm | Pack gap mm | CG over ground mm | Tip-over deg |
|---|---|---|---|---|---|
| S05 | 11.6 | 29.5 (node B7) | 31.9 | 103.5 | 63.4 |
| S07 | 11.6 | 29.5 (node B7) | 31.9 | 103.5 | 63.4 |
| S12 | 15.5 | 33.3 (node B7) | 35.8 | 107.4 | 62.7 |
| S11 | 11.6 | 29.5 (node B7) | 31.9 | 103.5 | 63.4 |

## Expected drop (E)

Each foot's own law: a 1.0 kg flat striker on the foot, crush mm and force N per height.

| Height cm | S05 foot | S07 foot | S07 foot b1 b5 | S12 foot | S12 foot b1 b5 | S11 foot | S11 foot b0 b6 | S11 foot b1 b5 |
|---|---|---|---|---|---|---|---|---|
| 5 | 3.4, 174 | 3.4, 174 | 2.7, 224 | 4.9, 113 | 3.4, 177 | 4.9, 111 | 3.4, 174 | 2.7, 224 |
| 10 | 6.2, 174 | 6.2, 174 | 4.9, 224 | 9.3, 113 | 6.2, 177 | 9.3, 111 | 6.2, 174 | 4.9, 224 |
| 15 | 9.0, 174 | 9.0, 174 | 7.1, 224 | 13.6, 113 | 8.9, 177 | 13.7, 111 | 9.0, 174 | 7.1, 224 |
| 20 | 11.8, 174 | 11.8, 174 | 9.3, 224 | 17.9, 113 | 11.7, 177 | 18.1, 111 | 11.8, 174 | 9.3, 224 |
| 25 | 14.6, 174 | 14.6, 174 | 11.5, 224 | 22.2, 113 | 14.5, 177 | 21.3, 371 | 14.6, 174 | 11.5, 224 |
| 30 | 17.4, 174 | 17.4, 174 | 13.7, 224 | 24.7, 437 | 17.2, 177 | 22.1, 917 | 17.4, 174 | 13.7, 224 |
| 40 | 21.4, 675 | 21.4, 675 | 18.1, 224 | 25.9, 1423 | 22.8, 178 | 22.8, 2080 | 21.4, 675 | 18.1, 224 |
| 50 | 22.3, 1792 | 22.3, 1792 | 21.2, 742 | 26.4, 2440 | 25.1, 980 | 23.2, 3260 | 22.3, 1792 | 21.2, 742 |

## Slicing prompts

One prompt per option, for the print and slicing session on the laptop (docs/generative.md, Save and print). The files are on the `claude/duet-version-u2vinb` branch.

### S05 (pick): all feet 15 %

```
Print and slicing session (opus, medium, computer control on the laptop). In the nox clone: git pull on main, then git fetch origin claude/duet-version-u2vinb && git checkout FETCH_HEAD -- duet/overseer/print/tpu_soft duet/bumpers/print_v2/overseer (the files only; stay on main).
Part: Overseer V2 soft feet S05, files duet/overseer/print/tpu_soft/ (43.0 g TPU 95A for 8 feet, each 28.0 x 28.0 x 33.0 mm, solid_check PASS): s05_foot_tpu.stl x 8 (nodes B0, B1, B2, B3, B4, B5, B6, B7), honeycomb 15 %, its s05_foot_tpu_solid_modifier.stl at 100 %. Plus 8 x duet/bumpers/print_v2/overseer/overseer_plate_pctg.stl (PCTG).
Bambu Studio, A1 mini, TPU 95A dried 70 C 8 h: import each file as saved (floor down, crown up, do not re-orient), no supports, 0.2 mm layers, 1 wall, 3 top / 2 bottom, 20-30 mm/s, fan low, about 230 C nozzle, 35 C bed; each _modifier.stl loaded on its part (same origin) at 100 %; a pause at the layer whose top is 6.6 mm (plate drop-in, bosses down). PCTG plates: 100 %, top face down, 0.16 mm, separate plate.
Ctrl+R slice; report time, filament g per foot against the README TPU grams (within 10 %), support g (should be 0), and that the pause sits at 6.6 mm with the pocket open. Check the honeycomb density matches each file's row.
Send to the A1 mini only after Spark says go. Then one row at the top of nox/print-log.md (State PRINTING), commit, push.
```

### S07 (runner-up): 15 / 15 / 17 %

```
Print and slicing session (opus, medium, computer control on the laptop). In the nox clone: git pull on main, then git fetch origin claude/duet-version-u2vinb && git checkout FETCH_HEAD -- duet/overseer/print/tpu_soft duet/bumpers/print_v2/overseer (the files only; stay on main).
Part: Overseer V2 soft feet S07, files duet/overseer/print/tpu_soft/ (43.7 g TPU 95A for 8 feet, each 28.0 x 28.0 x 33.0 mm, solid_check PASS): s07_foot_tpu.stl x 6 (nodes B0, B2, B3, B4, B6, B7), honeycomb 15 %, its s07_foot_tpu_solid_modifier.stl at 100 %; s07_foot_b1_b5_tpu.stl x 2 (nodes B1, B5), honeycomb 17 %, its s07_foot_b1_b5_tpu_solid_modifier.stl at 100 %. Plus 8 x duet/bumpers/print_v2/overseer/overseer_plate_pctg.stl (PCTG).
Bambu Studio, A1 mini, TPU 95A dried 70 C 8 h: import each file as saved (floor down, crown up, do not re-orient), no supports, 0.2 mm layers, 1 wall, 3 top / 2 bottom, 20-30 mm/s, fan low, about 230 C nozzle, 35 C bed; each _modifier.stl loaded on its part (same origin) at 100 %; a pause at the layer whose top is 6.6 mm (plate drop-in, bosses down). PCTG plates: 100 %, top face down, 0.16 mm, separate plate.
Ctrl+R slice; report time, filament g per foot against the README TPU grams (within 10 %), support g (should be 0), and that the pause sits at 6.6 mm with the pocket open. Check the honeycomb density matches each file's row.
Send to the A1 mini only after Spark says go. Then one row at the top of nox/print-log.md (State PRINTING), commit, push.
```

### S12 (runner-up): crown 37, 12 / 12 / 15 %

```
Print and slicing session (opus, medium, computer control on the laptop). In the nox clone: git pull on main, then git fetch origin claude/duet-version-u2vinb && git checkout FETCH_HEAD -- duet/overseer/print/tpu_soft duet/bumpers/print_v2/overseer (the files only; stay on main).
Part: Overseer V2 soft feet S12, files duet/overseer/print/tpu_soft/ (44.7 g TPU 95A for 8 feet, each 28.0 x 28.0 x 37.0 mm, solid_check PASS): s12_foot_tpu.stl x 6 (nodes B0, B2, B3, B4, B6, B7), honeycomb 12 %, its s12_foot_tpu_solid_modifier.stl at 100 %; s12_foot_b1_b5_tpu.stl x 2 (nodes B1, B5), honeycomb 15 %, its s12_foot_b1_b5_tpu_solid_modifier.stl at 100 %. Plus 8 x duet/bumpers/print_v2/overseer/overseer_plate_pctg.stl (PCTG).
Bambu Studio, A1 mini, TPU 95A dried 70 C 8 h: import each file as saved (floor down, crown up, do not re-orient), no supports, 0.2 mm layers, 1 wall, 3 top / 2 bottom, 20-30 mm/s, fan low, about 230 C nozzle, 35 C bed; each _modifier.stl loaded on its part (same origin) at 100 %; a pause at the layer whose top is 6.6 mm (plate drop-in, bosses down). PCTG plates: 100 %, top face down, 0.16 mm, separate plate.
Ctrl+R slice; report time, filament g per foot against the README TPU grams (within 10 %), support g (should be 0), and that the pause sits at 6.6 mm with the pocket open. Check the honeycomb density matches each file's row.
Send to the A1 mini only after Spark says go. Then one row at the top of nox/print-log.md (State PRINTING), commit, push.
```

### S11 (runner-up): 12 / 15 / 17 %

```
Print and slicing session (opus, medium, computer control on the laptop). In the nox clone: git pull on main, then git fetch origin claude/duet-version-u2vinb && git checkout FETCH_HEAD -- duet/overseer/print/tpu_soft duet/bumpers/print_v2/overseer (the files only; stay on main).
Part: Overseer V2 soft feet S11, files duet/overseer/print/tpu_soft/ (41.7 g TPU 95A for 8 feet, each 28.0 x 28.0 x 33.0 mm, solid_check PASS): s11_foot_tpu.stl x 4 (nodes B2, B3, B4, B7), honeycomb 12 %, its s11_foot_tpu_solid_modifier.stl at 100 %; s11_foot_b0_b6_tpu.stl x 2 (nodes B0, B6), honeycomb 15 %, its s11_foot_b0_b6_tpu_solid_modifier.stl at 100 %; s11_foot_b1_b5_tpu.stl x 2 (nodes B1, B5), honeycomb 17 %, its s11_foot_b1_b5_tpu_solid_modifier.stl at 100 %. Plus 8 x duet/bumpers/print_v2/overseer/overseer_plate_pctg.stl (PCTG).
Bambu Studio, A1 mini, TPU 95A dried 70 C 8 h: import each file as saved (floor down, crown up, do not re-orient), no supports, 0.2 mm layers, 1 wall, 3 top / 2 bottom, 20-30 mm/s, fan low, about 230 C nozzle, 35 C bed; each _modifier.stl loaded on its part (same origin) at 100 %; a pause at the layer whose top is 6.6 mm (plate drop-in, bosses down). PCTG plates: 100 %, top face down, 0.16 mm, separate plate.
Ctrl+R slice; report time, filament g per foot against the README TPU grams (within 10 %), support g (should be 0), and that the pause sits at 6.6 mm with the pocket open. Check the honeycomb density matches each file's row.
Send to the A1 mini only after Spark says go. Then one row at the top of nox/print-log.md (State PRINTING), commit, push.
```
