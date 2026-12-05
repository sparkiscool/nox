# Bumper coupons (3 Dec)

Print tests of the picked bumpers: each one a PCTG node with its sockets and seat, plus its foaming-TPU dome, held by one
centre M2 screw. Made by `duet/bumpers/finalize.py` from `duet/lib/bumper.py`; numbers in `duet/results/bumper_study.json`
(`drones.<drone>.coupons`). Every file reads PASS on `nox/solid_check.py`.

| File | What | Mass g | Solid check |
|---|---|---|---|
| `scout_t0_node_pctg.stl` | Scout top corner node T0 (rod node, hub 3.6) | 3.84 | PASS |
| `scout_t0_bumper_tpu.stl` | its dome: R 18, 60 deg, gyroid 25 %, sunk 4.36 | 2.25 | PASS |
| `scout_b0_node_pctg.stl` | Scout bottom corner foot B0 (rod node) | 2.52 | PASS |
| `scout_b0_bumper_tpu.stl` | its dome: R 18, 60 deg, 25 %, sunk 4.36 | 2.18 | PASS |
| `scout_b1_node_pctg.stl` | Scout pod node B1 (8 sockets, a 6 x 4 tube, hub 6.2) | 6.95 | PASS |
| `scout_b1_bumper_tpu.stl` | its dome: R 18, 53 deg, 25 %, sunk 4.24 | 1.87 | PASS |
| `overseer_t0_node_pctg.stl` | Overseer roof node T0 | 5.65 | PASS |
| `overseer_t0_bumper_tpu.stl` | its dome: R 20, 70 deg, 20 %, sunk 2.84 | 3.01 | PASS |
| `overseer_b1_node_pctg.stl` | Overseer rim node B1 (hub 5.6) | 5.30 | PASS |
| `overseer_b1_bumper_tpu.stl` | its dome: R 20, 70 deg, 25 %, sunk 2.84 | 3.28 | PASS |

Masses are E: PCTG at 1.21 solid; TPU with a 0.45 mm skin at 1.20 and the gyroid at the listed infill.

## Print

- **Dome (foaming TPU, printed unfoamed).** Dry 70 C for 8 h. About 190 C so it does not foam (wall density 1.20, the
  crush law's basis); at 190 C the maker's data needs about 113 % flow (`duet/research/print_materials.md`, E). 20 to
  30 mm/s, fan low, 0.2 mm layers, 1 wall, 3 top and 2 bottom layers, gyroid at the listed infill. Crown up on its foot
  ring, no supports (overhang past 45 deg: 0.5 to 2.1 mm2 per dome, the slot roofs are 45 deg tents). Weigh it: it should
  land within 10 % of the mass above, or the flow is off.
- **Node (PCTG).** Bumper axis up (the insert's face on top, insert axis along Z), tree supports, 0.16 to 0.20 mm layers,
  all perimeters round the insert boss. Sockets near the bed's plane are teardrops with 0.1 extra; every socket has a
  0.6 x 45 deg lead-in and a 1.0 vent from its blind end (the vent exits clear of the dome).
- Each pair fits the A1 mini many times over; print time E: Scout dome about 30 min, Overseer dome about 43 min.

## Hardware (per bumper, E)

- 1 x M2 x 4 button head, ISO 7380, A2 steel, 1.3 mm hex key.
- 1 x M2 wide washer, 8 x 0.6 (steel).
- 1 x M2 brass heat-set insert, 3.0 long, in a 3.2 x 4.0 deep pilot (2.0 wall round it, boss 7.2).
- Counts: Scout 12, Overseer 16 (28 sets; about 0.49 g a set).

## Fit it

1. Set the insert with the iron at 280 to 290 C (10 to 20 C over the PCTG print temperature, E), flush with the face,
   held flat until it sets.
2. Slide the tubes in dry (3.0 x 1.5 tube in 3.2, 6 x 4 tube in 6.2); they should go in by hand.
3. Push the dome on along its axis: the collars run up its slots, which key it against spin.
4. Drop the washer and screw down the counterbore (9 mm across) and drive it with the 1.3 key until the washer lands on the
   PCTG face. Stop there: the face is the stop and the washer's rim squeezes the TPU shelf 0.2 mm. No glue.

## Hand checks

- Fit: tubes slide in by hand, the dome slides on without forcing, the screw bottoms on the face, not on the TPU.
- Squash: press the crown with a thumb; it should give evenly and come back. Push it about 8 mm (a vice or a press): the
  head must still sit under the crushed TPU (designed 1.4 to 2.4 mm of travel to spare).
- Pull: the dome must not come off the node by hand with the screw in.
- Weigh both parts against the table.
