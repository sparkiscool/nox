# Duet Scout topology runs (Spark's v2 engine, duet/topo)

Updated 2026-12-03 10:37 UTC by duet/scout/topo_index.py. Setups: duet/scout/topo/<pass>/<part>/ (topo_prep.py); runs: duet/scout/topo_run.py. Mass drawn = the part as designed today; worst index = topo/build.py strength on the same grid and cases (lower is stronger). Gate = nox/solid_check.py on the exact file (erode 0.9) / again at erode 1.0 (no wall under 2.0).

| part | setup hash | pass | status | mass g drawn / topo | worst index drawn / topo | gate | print axis | fmm path |
|---|---|---|---|---|---|---|---|---|
| B1 | - | pass1 | stalled or queued (it   3 beta    4 J  13.6267 vol 0.1708 (dil 0.3683 g +0.255) grey 34.7% ch 0.100 worst cra) | - / - | - / - | - | down None (build +z in the print frame) | - |
| B1 | 4b38b92705c3 | pass1_smoke | done, not accepted | 6.29 / 7.90 | 0.524 / 0.470 | PASS / under 2.0 | down [-0.142, -0.8471, -0.5121] (build +z in the print frame) | scipy_edt_fallback |
| B3 | - | pass1 | running (audit: memory: build before the solid check: estimated peak 0.5 GB (held 0.33, gate 0.17, ) | - / - | - / - | - | down None (build +z in the print frame) | - |
| B3 | cf9d9c6ba595 | pass1_smoke | accepted | 8.63 / 14.21 | 2.776 / 1.340 | PASS / 2.0 ok | down [0.9474, -0.025, -0.3191] (build +z in the print frame) | scipy_edt_fallback |
| M7 | dba95529cadd | pass1_smoke | accepted | 1.56 / 1.78 | 0.038 / 0.033 | PASS / 2.0 ok | down [-0.002, 0.032, -0.9995] (build +z in the print frame) | scipy_edt_fallback |
| M7 | - | pass1_smoke_h08 | stalled or queued (it   5 beta    8 J   2.0634 vol 0.1551 (dil 0.4786 g -0.198) grey 21.1% ch 0.100 worst cor) | - / - | - / - | - | down None (build +z in the print frame) | - |
| M7 | - | pass1_smoke_mg | stalled or queued (it   3 beta    4 J   9.4060 vol 0.0677 (dil 0.2561 g -0.151) grey 21.0% ch 0.100 worst cra) | - / - | - / - | - | down None (build +z in the print frame) | - |
| T0 | 7d7c9069ead3 | pass1_smoke_h08 | refused | 3.96 / - | - / - | - | down [0.3229, 0.5618, -0.7617] (build +z in the print frame) | scipy_edt_fallback |
| core | - | pass1_smoke | running (layout: beta 16 done: eroded design 81 bodies, main 34.1%; drawn bodies outside the main b) | - / - | - / - | - | down None (build +z in the print frame) | - |
| cradle | 4695131081f3 | pass1_smoke | hold_released_fail | 3.46 / 4.62 | 0.059 / 0.043 | FAIL / under 2.0 | down [-1.0, 0.0, 0.0] (build +z in the print frame) | scipy_edt_fallback |
| head | - | pass1_smoke | running (  support default: 51 cells, 182 nodes) | - / - | - / - | - | down None (build +z in the print frame) | - |
| pod1 | - | pass1_smoke_h08 | stalled or queued (  support sockets: 3319 cells, 5506 nodes) | - / - | - / - | - | down None (build +z in the print frame) | - |
