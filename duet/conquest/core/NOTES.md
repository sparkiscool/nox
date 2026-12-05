Superseded 5 Dec by Spark's ducted layout (core_b); kept for record.

# Conquest core A (the V2 Overseer core flying without its cage): stopped at the comparison stage

Tags: F frame model, E estimate, C drawn.

## What exists
- `model.py`: the core's frame model. The V2 frame and assembly (read only) with every cage node, rod, foot and top taken off. A layout adds its own members. Cases:
  - flight: 4 g + 2 g lateral, 13 N and 0.25 N m a motor, the core held;
  - landing: 711 N at a landing hard point, 0 / 15 / 30 deg, with inertia relief, plus flat 29.2 g;
  - hit: 711 N level at a hit hard point;
  - handling: 50 N at every member middle and outer node;
  - modes: pods against 185 Hz (DEFAULT, 1.1 x the full-thrust 1P), L2, cameras and FC against 100 Hz.
- `compare.py`: the candidate families (arms, pod hubs, head, side cameras, rear camera, carrier, hard points). Only arms and pods were run.
- `results/compare.json`: those runs.
- No meshes, design script, assembly, hardpoints.json or pictures were made.

## Mass (F/E, the model's bookkeeping)
- V2 less the cage, reference ties: about 1925 g without armor (1902 to 2018 g across the arm field).
- Hover about 11.9 min at 1900 g (E, duet/tests/propulsion.py, the X2216 880 / 1045 table). The armor's mass is not in this figure.

## Arm comparison
All on the same reference: head HL to CQF and HB, side cameras on a 6x4 V to the core, rear camera plus a 3 mm rod to CTR, three-hub pods. Each row gives structure g and the worst index for flight / landing / hit / handling, then pod first modes front / rear.

| Arm | Structure | Indices | Pods |
|---|---|---|---|
| a5 6x4 top + 6x4 low | 98 g | 0.03 / 0.30 / 0.39 / 0.71 | 218 / 55 Hz |
| a14 6x4 V + 3 mm splayed | 104 g | 0.09 / 0.47 / 0.75 / 0.71 | 187 / 116 Hz |
| a8 twin 6x4 splayed + 3 mm low | 107 g | 0.04 / 0.53 / 0.28 / 0.71 | 160 / 99 Hz |
| a4 V2's V (6x4 top + 3 mm low) | 91 g | 0.06 / 0.52 / 0.64 / 0.71 | 154 / 41 Hz |

- Single tubes, 3 mm and printed arms: single 6x4 pods 38 to 63 Hz; 3 mm and printed plates fail strength by 2 to 28 x; the printed box arm is +90 g at 41 Hz.
- No candidate passed. The rear pods' first mode, a sideways rocking with no head tie beside them, stays between 41 and 116 Hz against 185.
- The front pods pass only where the head's HL tie braces them.
- Pod hubs: splitting the pod's single node into top and low hubs cut a4's landing index from 0.82 to 0.52.

## Open when stopped
- The rear pods need sideways bracing (a tie to the carrier or a side rail). Otherwise the 185 Hz target has to change.
- The side cameras on the 6x4 core V read 49 Hz (F) against 100.
- The head (L2) reads 150 to 240 Hz (F) with the bottom HB node.
