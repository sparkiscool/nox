# Duet Scout topology runs (Spark's v2 engine, duet/topo)

Updated 2026-12-03 11:55 UTC by duet/scout/topo_index.py. Setups: duet/scout/topo/<pass>/<part>/ (topo_prep.py); runs: duet/scout/topo_run.py. Mass drawn = the part as designed today; worst index = topo/build.py strength on the same grid and cases (lower is stronger). Gate = nox/solid_check.py on the exact file (erode 0.9) / again at erode 1.0 (no wall under 2.0).

| part | setup hash | pass | status | mass g drawn / topo | worst index drawn / topo | gate | print axis | fmm path |
|---|---|---|---|---|---|---|---|---|
| B1 | - | pass1 | stalled or queued (it   3 beta    4 J  13.6267 vol 0.1708 (dil 0.3683 g +0.255) grey 34.7% ch 0.100 worst cra) | - / - | - / - | - | down None (build +z in the print frame) | - |
| B1 | 4b38b92705c3 | pass1_smoke | done, not accepted | 6.29 / 7.90 | 0.524 / 0.470 | PASS / under 2.0 | down [-0.142, -0.8471, -0.5121] (build +z in the print frame) | scipy_edt_fallback |
| B3 | cf9d9c6ba595 | pass1 | accepted | 8.63 / 14.04 | 2.776 / 0.486 | PASS / 2.0 ok | down [0.9474, -0.025, -0.3191] (build +z in the print frame) | scipy_edt_fallback |
| B3 | cf9d9c6ba595 | pass1_smoke | accepted | 8.63 / 14.93 | 2.776 / 1.964 | PASS / 2.0 ok | down [0.9474, -0.025, -0.3191] (build +z in the print frame) | scipy_edt_fallback |
| B7 | 2e61e7424bda | pass1 | accepted | 4.21 / 4.92 | 0.669 / 0.305 | PASS / 2.0 ok | down [-0.822, -0.022, -0.569] (build +z in the print frame) | scipy_edt_fallback |
| B7 | 2e61e7424bda | pass1_smoke | accepted | 4.21 / 4.80 | 0.669 / 0.332 | PASS / 2.0 ok | down [-0.822, -0.022, -0.569] (build +z in the print frame) | scipy_edt_fallback |
| M7 | dba95529cadd | pass1_smoke | accepted | 1.56 / 1.78 | 0.038 / 0.033 | PASS / 2.0 ok | down [-0.002, 0.032, -0.9995] (build +z in the print frame) | scipy_edt_fallback |
| M7 | - | pass1_smoke_h08 | stalled or queued (it   5 beta    8 J   2.0634 vol 0.1551 (dil 0.4786 g -0.198) grey 21.1% ch 0.100 worst cor) | - / - | - / - | - | down None (build +z in the print frame) | - |
| M7 | - | pass1_smoke_mg | stalled or queued (it   3 beta    4 J   9.4060 vol 0.0677 (dil 0.2561 g -0.151) grey 21.0% ch 0.100 worst cra) | - / - | - / - | - | down None (build +z in the print frame) | - |
| T0 | fa0c9cb10b45 | pass1 | done, not accepted | 3.96 / 4.05 | 0.455 / 0.565 | PASS / 2.0 ok | down [0.3229, 0.5618, -0.7617] (build +z in the print frame) | scipy_edt_fallback |
| T0 | fa0c9cb10b45 | pass1_smoke | done, not accepted | 3.96 / 4.23 | 0.455 / 0.512 | PASS / 2.0 ok | down [0.3229, 0.5618, -0.7617] (build +z in the print frame) | scipy_edt_fallback |
| T0 | 7d7c9069ead3 | pass1_smoke_h08 | refused | 3.96 / - | - / - | - | down [0.3229, 0.5618, -0.7617] (build +z in the print frame) | scipy_edt_fallback |
| T2 | c9112eb6a545 | pass1 | accepted | 3.95 / 4.08 | 8.998 / 8.707 | PASS / 2.0 ok | down [-0.4129, 0.4929, -0.7659] (build +z in the print frame) | scipy_edt_fallback |
| T2 | c9112eb6a545 | pass1_smoke | accepted | 3.95 / 4.49 | 8.998 / 3.348 | PASS / 2.0 ok | down [-0.4129, 0.4929, -0.7659] (build +z in the print frame) | scipy_edt_fallback |
| core | 64a69f746aff | pass1 | done, not accepted | 68.59 / 70.70 | 1.408 / 2.717 | FAIL / under 2.0 | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| core | 64a69f746aff | pass1_smoke | done, not accepted | 68.59 / 75.35 | 1.408 / 2.456 | FAIL / under 2.0 | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| core | - | pass1_smoke_v1 | stalled or queued (layout: beta 16 done: eroded design 81 bodies, main 34.1%; drawn bodies outside the main b) | - / - | - / - | - | down None (build +z in the print frame) | - |
| cradle | 4695131081f3 | pass1_smoke | hold_released_fail | 3.46 / 4.62 | 0.059 / 0.043 | FAIL / under 2.0 | down [-1.0, 0.0, 0.0] (build +z in the print frame) | scipy_edt_fallback |
| head | cd1ed373bee2 | pass1 | accepted | 8.33 / 8.95 | 0.273 / 0.123 | PASS / 2.0 ok | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| head | cd1ed373bee2 | pass1_smoke | accepted | 8.33 / 11.06 | 0.273 / 0.089 | PASS / 2.0 ok | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod1 | - | pass1 | running (layout done: 986 s, peak 0.761608 GB) | - / - | - / - | - | down None (build +z in the print frame) | - |
| pod1 | ac2c8ab074dc | pass1_smoke | accepted | 4.05 / 5.40 | 0.312 / 0.188 | PASS / 2.0 ok | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod1 | - | pass1_smoke_h08 | stalled or queued (  support sockets: 3319 cells, 5506 nodes) | - / - | - / - | - | down None (build +z in the print frame) | - |
| pod2 | - | pass1 | running (it   5 beta    4 J   5.9201 vol 0.2460 (dil 0.4736 g +1.182) grey 43.8% ch 0.100 worst mot) | - / - | - / - | - | down None (build +z in the print frame) | - |
| pod2 | f59ce82b73ba | pass1_smoke | done, not accepted | 4.06 / 5.06 | 0.200 / 0.208 | PASS / 2.0 ok | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
