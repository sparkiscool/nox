# Overseer V2 TPU2 drop coupons: the pick and its runner-up (5 Dec)

The TPU2 field's pick, **Y01: crown 33, 15 % one rate; front corners stop under 16; sides 20 % one rate**, and its best runner-up as drop coupons, so the bench checks each foot's plateau and stop before the eight feet are printed. Why these feet: `duet/overseer/TPU_V2.md`. Made by `duet/overseer/tpu2_build.py`; every STL here, modifiers included, reads PASS on `nox/solid_check.py` (11 of 11). Tags: C drawn, E estimate (each foot's crush law, `duet/overseer/tpu2.py`), M mesh.

## Print order

1. PCTG plates: `../print_v2/overseer/overseer_plate_pctg.stl` x 7 (one for each coupon foot and the control, one spare). 100 %, top face on the bed, bosses up, 0.16 mm; 2.4 mm thick or under at the stadium.
2. Seat block: `../print_v2/overseer/overseer_seat_coupon_pctg.stl` x 1 (every foot here sits on today's face); block bottom on the bed, dish up, 4 walls, 40 % gyroid; heat-set two Ruthex M3 flush with the floor.
3. The control, today's foot: `../print_v2/overseer/overseer_foot_tpu.stl` with its solid and cap modifiers (print_v2 README), x 1. If it was printed for the 4 Dec coupons, reuse it.
4. The coupons below, one each, the pick's first.
5. Pre-crush and drop every foot (below), then decide.
6. Only after the decision: the set, `../../overseer/print_tpu2/` (`overseer_v2_foot_tpu2.stl` x 4 on B2, B3, B4, B7; `overseer_v2_foot_b0_b6_tpu2.stl` x 2 on B0, B6; `overseer_v2_foot_b1_b5_tpu2.stl` x 2 on B1, B5), with 8 plates, 16 M3 x 12 button heads and 16 Ruthex M3. The top ring stays bare (Spark 5 Dec).

## Files

Every TPU part: TPU 95A, 0.2 mm layers, 1 wall, 3 top / 2 bottom layers, 20 to 30 mm/s, fan low, crown up as saved (do not re-orient), no supports; load each `_modifier.stl` on its part (same origin) at the setting below; a pause at the layer whose top is 6.6 mm (drop a plate in, bosses down, flush with the pocket, resume). Dry the TPU 70 C for 8 h.

| File | Coupon | Slicer | TPU g (E) | Fitted g (E) | Size mm (M) |
|---|---|---|---|---|---|
| `overseer_foot_y01.stl` | pick Y01, foot on B2, B3, B4, B7 | the part: honeycomb 15 % | 5.379 | 7.713 | 28.0 x 28.0 x 33.0 |
| `overseer_foot_y01_solid_modifier.stl` | pick Y01, foot on B2, B3, B4, B7 | modifier at 100 % (the zone under the plate) |  |  |  |
| `overseer_foot_b0_b6_y01.stl` | pick Y01, foot b0 b6 on B0, B6 | the part: honeycomb 15 % | 6.09 | 8.424 | 28.0 x 28.0 x 33.0 |
| `overseer_foot_b0_b6_y01_solid_modifier.stl` | pick Y01, foot b0 b6 on B0, B6 | modifier at 100 % (the zone under the plate) |  |  |  |
| `overseer_foot_b0_b6_y01_stop_30_modifier.stl` | pick Y01, foot b0 b6 on B0, B6 | modifier: honeycomb 30 % (the stop, a cylinder low in the column) |  |  |  |
| `overseer_foot_b1_b5_y01.stl` | pick Y01, foot b1 b5 on B1, B5 | the part: honeycomb 20 % | 6.213 | 8.547 | 28.0 x 28.0 x 33.0 |
| `overseer_foot_b1_b5_y01_solid_modifier.stl` | pick Y01, foot b1 b5 on B1, B5 | modifier at 100 % (the zone under the plate) |  |  |  |
| `overseer_foot_y06.stl` | runner-up Y06, foot on B2, B3, B4, B7 | the part: honeycomb 15 % | 5.379 | 7.713 | 28.0 x 28.0 x 33.0 |
| `overseer_foot_y06_solid_modifier.stl` | runner-up Y06, foot on B2, B3, B4, B7 | modifier at 100 % (the zone under the plate) |  |  |  |
| `overseer_foot_b0_b1_b5_b6_y06.stl` | runner-up Y06, foot b0 b1 b5 b6 on B0, B1, B5, B6 | the part: honeycomb 20 % | 6.213 | 8.547 | 28.0 x 28.0 x 33.0 |
| `overseer_foot_b0_b1_b5_b6_y06_solid_modifier.stl` | runner-up Y06, foot b0 b1 b5 b6 on B0, B1, B5, B6 | modifier at 100 % (the zone under the plate) |  |  |  |
| `../print_v2/overseer/overseer_foot_tpu.stl` + 2 modifiers | control, today's foot | print_v2 README | 3.958 | 6.292 | 28.0 x 28.0 x 21.0 |

Weigh each TPU part: within 10 % of its TPU grams, or the flow is off.

## Pre-crush, then drop

**Pre-crush every foot 30 times** by hand (a flat board, body weight, about half the column each time) before the first drop and before fitting: printed TPU honeycombs soften 10 to 40 % over their first 15 to 30 crushes, then hold (Gavazzoni 2021, Bustihan 2025: TPU_V2.md section 3); the crush laws are the settled ones.

**Rig** (as the 4 Dec coupons): the seat block flat on concrete, the foot on it with its plate and two M3 x 12, crown up; a 1.0 kg flat steel striker on a vertical guide (a tube over the foot, or a rod), dropped from each height. **Witness:** fill the counterbores over the screw heads with modelling clay level with the crown; after each drop measure the clay left over a head with the caliper's depth rod: crush = (crown to head) minus clay left. Refill between drops. Stop a foot at the first height where the clay is flattened to a head.

**Expected, flat** (crush mm, force N, E: each foot's own law, the striker's energy m g h):

| Height cm | today's foot (control) | Y01 foot | Y01 foot b0 b6 | Y01 foot b1 b5 | Y06 foot | Y06 foot b0 b1 b5 b6 |
|---|---|---|---|---|---|---|
| crown to head | 12.9 | 24.9 | 24.9 | 24.9 | 24.9 | 24.9 |
| 5 | 3.4, 170 | 3.4, 174 | 4.0, 141 | 2.1, 310 | 3.4, 174 | 2.1, 310 |
| 10 | 5.6, 252 | 6.2, 174 | 7.4, 142 | 3.7, 310 | 6.2, 174 | 3.7, 310 |
| 15 | 7.6, 253 | 9.0, 174 | 10.9, 144 | 5.3, 310 | 9.0, 174 | 5.3, 310 |
| 20 | 9.5, 254 | 11.8, 174 | 13.2, 419 | 6.9, 310 | 11.8, 174 | 6.9, 310 |
| 25 | 10.9, 690 | 14.6, 174 | 14.4, 436 | 8.5, 310 | 14.6, 174 | 8.5, 310 |
| 30 | 11.3, 1528 | 17.4, 174 | 15.5, 438 | 10.1, 310 | 17.4, 174 | 10.1, 310 |
| 40 | 11.8, 3386 | 21.4, 675 | 17.7, 443 | 13.2, 310 | 21.4, 675 | 13.2, 310 |
| 50 | 12.0, 5314 | 22.3, 1792 | 19.4, 890 | 16.4, 310 | 22.3, 1792 | 16.4, 310 |

**Decision.**
- At 10 and 15 cm each coupon's crush lands within about 1 mm of its column: the plateau is right. Further off: that density's plateau is off; refit the law (`duet/overseer/tpu2.py`, from `duet/bumpers/v3.py`) and rerun `python3 duet/overseer/tpu2_field.py screen <id>` before the set is printed.
- A foot with a stop: past the height where its force jumps in the table, the crush grows by under 1 mm a step (the stop holds); if it runs on, the stop's density is too low.
- At 30 cm (the design landing) no foot here flattens the clay to a head. The pick's set is printed only when its coupons pass both checks; if the pick fails and the runner-up passes, the runner-up's set is printed instead (its files: `python3 duet/overseer/tpu2_build.py` after the pick moves in `duet/results/overseer_v2_tpu_field.json`).
- Write each height's crush and how the foot ended in `duet/bumpers/STATUS.md`.

## Slicing prompt

```
Print and slicing session (opus, medium, computer control on the laptop). In the nox clone: git pull on main, then git fetch origin claude/duet-version-u2vinb && git checkout FETCH_HEAD -- duet/bumpers/print_v3 duet/bumpers/print_v2 duet/overseer/print_tpu2 (the files only; stay on main).
Parts: Overseer V2 TPU2 drop coupons, files duet/bumpers/print_v3/ (all solid_check PASS), print order as its README: 7 x print_v2/overseer/overseer_plate_pctg.stl, 1 x print_v2/overseer/overseer_seat_coupon_pctg.stl, 1 x print_v2/overseer/overseer_foot_tpu.stl (the control, unless already printed), then 1 each of overseer_foot_y01.stl, overseer_foot_b0_b6_y01.stl, overseer_foot_b1_b5_y01.stl, overseer_foot_y06.stl, overseer_foot_b0_b1_b5_b6_y06.stl.
Bambu Studio, A1 mini. Import as saved (crown up, do not re-orient), no supports.
TPU 95A parts: 0.2 mm layers, 1 wall, 3 top / 2 bottom, 20-30 mm/s, fan low; each part's honeycomb density and each *_modifier.stl's setting from the README Files table (load each modifier on its part, same origin); the control as the print_v2 README. Every TPU part: a pause at the 6.6 mm layer (plate drop-in, bosses down).
PCTG: plates 100 % top face down, 0.16 mm; seat block 4 walls 40 % gyroid, dish up.
Ctrl+R slice; report time, filament g per part against the README TPU grams (within 10 %), that the pause sits at 6.6 mm with the pocket open to 6.4, and that each stop modifier sits low in the column (from the plate cover up). No support anywhere.
Send to the A1 mini only after Spark says go. Then one row at the top of nox/print-log.md (State PRINTING), commit, push.
```
