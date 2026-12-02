# Baseline validation: Duet frame solver vs Spark's repo

Repo: `/home/claude/sparkiscool/noxen` at 3390ad1, read-only (imported, nothing written). Solver: `duet/tests/frame.py`.

## Overseer

Model: `duet/baseline/overseer.frame.json` from `tools/cage_loads.py build()` with the masses of the repo's record (`systems/overseer.cage_loads.json` model.masses_g, 2951.7 g). The repo's STIFF links (E 200 GPa beams from the core and head points) are exact rigid bodies here; everything else is the same element, the same cases, the same contact and lift-off logic.

### A. Against the repo's own code on the same inputs (every case, every member)

| inputs | mass g | contact faces and lift-offs match | worst N error | worst end-shear error | worst Euler ratio difference |
|---|---|---|---|---|---|
| record masses | 2951.7 | yes | 0.795 % (tube 5-12 in crash 35 g dir (+0.00 +0.00 -1.00) on face 0-1-2-3: -18.8 vs -18.6) | 0.31 % | 0.0050 (max 6.86 vs 0.78) |
| current masses | 3657.8 | yes | 1.361 % (tube 0-5 in crash 35 g dir (+0.00 +0.00 -1.00) on face 0-1-2-3: 22.6 vs 22.3) | 0.35 % | 0.0050 (max 8.54 vs 1.06) |

Errors are relative, with a 20 N floor on N (2 N on shear) so near-zero members do not dominate. The residual is the STIFF links' compliance in the repo's model.

### B. Against the published record (`systems/overseer.cage_loads.json`, 29 Oct)

Mass: record 2951.7 g, export 2951.7 g. The record was computed before the 30 Oct move of the four bay-tie hub ends from z -5.1 to -9.0 (the cage json says the frame model was not rerun); the export uses today's geometry, so the bay ties and their neighbours differ by a few %.

| member | record max abs N | Duet T3 | diff |
|---|---|---|---|
| core tie front.1 | 571.9 | 572.5 | +0.1 % |
| tube 6-10 | 524.6 | 526.9 | +0.4 % |
| bay tie -1+1.2 | 487.5 | 501.1 | +2.8 % |
| bay tie -1-1.2 | 475.0 | 488.5 | +2.8 % |
| tube 11-13 | 456.2 | 456.5 | +0.1 % |
| tube 3-18 | 431.5 | 425.1 | -1.5 % |
| tube 1-19 | 430.4 | 423.8 | -1.5 % |
| core tie front.2 | 424.6 | 424.6 | -0.0 % |
| tube 2-18 | 404.9 | 403.3 | -0.4 % |
| tube 2-19 | 397.0 | 395.3 | -0.4 % |

| tube (worst Euler) | record ratio | Duet T3 |
|---|---|---|
| tube 11-18 | 0.78 | 0.78 |
| tube 12-19 | 0.78 | 0.78 |
| tube 5-12 | 0.76 | 0.76 |
| tube 5-11 | 0.75 | 0.76 |
| tube 18-19 | 0.67 | 0.67 |

## Scout v5

Model: `duet/baseline/scout_v5.frame.json` from `tools/scout_v5_shape.py frame_check()` (cage without the head stays, core rigid at the record's 596.8 g, (1.4, 0.2, -4.4)), all of `tools/scout_cage_loads.py`'s cases with node_hits and side_landing (34 cases).

### A. Against the repo's own code on the same inputs (every case, every member)

- contact faces, lift-offs and corner-hit supports match: yes
- worst axial N error 0.372 % (BL1-K1 in corner hit 35 g on W3 alone, dir (+0.71 -0.71 -0.0: 9.3 vs 9.4); end shear 2.50 %; end moment 0.52 % (floors 20 N, 2 N, 100 N mm)
- free-free modes: Duet [104.3, 166.5, 172.3] Hz, repo [104.3, 166.5, 172.3] Hz
- cage deflection per case: largest difference 0.0050 mm; Euler ratio: largest difference 0.0050

### B. Against the published record (`systems/scout_v5.cage_loads.json`)

Mass: record 881.1 g, export 881.1 g. Modes: record [104.3, 166.5, 172.3] Hz, Duet [104.3, 166.5, 172.3] Hz.

| rod | record compression N | Duet T3 |
|---|---|---|
| RS1-P5 | 307.4 | 307.4 |
| RS0-P2 | 307.3 | 307.3 |
| RS1-P6 | 301.9 | 301.9 |
| RS0-P1 | 301.8 | 301.8 |
| BN0-K0 | 278.5 | 278.5 |
| BN1-K3 | 277.9 | 277.8 |
| P6-R7 | 206.9 | 206.9 |
| R0-P1 | 206.8 | 206.8 |

| rod | record Euler (node to node, `euler_node`) | Duet T3 |
|---|---|---|
| RS1-R7 | 0.92 | 0.92 |
| RS0-R0 | 0.92 | 0.92 |
| RS1-P4 | 0.83 | 0.83 |
| RS0-P3 | 0.83 | 0.83 |
| RS1-P5 | 0.80 | 0.80 |
| RS0-P2 | 0.80 | 0.80 |

| rod | record end moment N mm | Duet T3 |
|---|---|---|
| BN1-K3 | 449 | 449 |
| BN0-K0 | 449 | 449 |
| K3-K4 | 141 | 141 |
| K0-K4 | 141 | 141 |
| BQ3-K3 | 116 | 116 |

| case (softest five) | record deflection mm | Duet T3 |
|---|---|---|
| crash 35 g dir (+0.00 +0.00 -1.00) on K4-K0-K3-K1-K2 | 1.24 | 1.24 |
| crash 35 g dir (-0.58 +0.58 -0.58) on TB-K2-K1 | 0.73 | 0.73 |
| corner hit 35 g on K1 alone, dir (-0.56 +0.60 -0.57) | 0.72 | 0.72 |
| corner hit 35 g on K2 alone, dir (-0.55 -0.60 -0.57) | 0.72 | 0.72 |
| corner hit 35 g on K0 alone, dir (+0.58 +0.59 -0.56) | 0.71 | 0.71 |

The record's own `euler` column is on the cut length floor to floor (scout_v5_shape main); `euler_node` is the frame model's node-to-node value, which Duet T3 reports for every design.

