# Duet Scout topology runs (Spark's v2 engine, duet/topo)

Updated 2026-12-03 16:37 UTC by duet/scout/topo_index.py. Setups: duet/scout/topo/<pass>/<part>/ (topo_prep.py); runs: duet/scout/topo_run.py. Mass drawn = the part as designed today; worst index = topo/build.py strength on the same grid and cases (lower is stronger). Gate = nox/solid_check.py on the exact file (erode 0.9) / again at erode 1.0 (no wall under 2.0).

| part | setup hash | pass | status | mass g drawn / topo | worst index drawn / topo | gate | print axis | fmm path |
|---|---|---|---|---|---|---|---|---|
| B0 | caf413e6a4d4 | pass1 | done, not accepted | 2.79 / 3.22 | 0.252 / 0.227 | FAIL / under 2.0 | down [-0.605, -0.661, -0.444] (build +z in the print frame) | scipy_edt_fallback |
| B0 | caf413e6a4d4 | pass1_smoke | done, not accepted | 2.79 / 3.26 | 0.252 / 0.290 | FAIL / under 2.0 | down [-0.605, -0.661, -0.444] (build +z in the print frame) | scipy_edt_fallback |
| B0 | 163b2018f7c6 | pass2 | done, not accepted | 2.47 / 2.51 | 0.037 / 0.037 | PASS / under 2.0 | down [-0.605, -0.661, -0.444] (build +z in the print frame) | scipy_edt_fallback |
| B0 | 163b2018f7c6 | pass2_smoke | done, not accepted | 2.47 / 2.52 | 0.037 / 0.037 | PASS / under 2.0 | down [-0.605, -0.661, -0.444] (build +z in the print frame) | scipy_edt_fallback |
| B0 | 74fcf491e3c4 | pass3 | done, not accepted | 2.47 / 2.51 | 0.039 / 0.039 | PASS / under 2.0 | down [-0.605, -0.661, -0.444] (build +z in the print frame) | scipy_edt_fallback |
| B0 | 74fcf491e3c4 | pass3_smoke | done, not accepted | 2.47 / 2.52 | 0.039 / 0.039 | PASS / under 2.0 | down [-0.605, -0.661, -0.444] (build +z in the print frame) | scipy_edt_fallback |
| B1 | - | pass1 | stalled or queued (it   3 beta    4 J  13.6267 vol 0.1708 (dil 0.3683 g +0.255) grey 34.7% ch 0.100 worst cra) | - / - | - / - | - | down None (build +z in the print frame) | - |
| B1 | 4b38b92705c3 | pass1_smoke | done, not accepted | 6.29 / 7.90 | 0.524 / 0.470 | PASS / under 2.0 | down [-0.142, -0.8471, -0.5121] (build +z in the print frame) | scipy_edt_fallback |
| B1 | dd271f1715b6 | pass2_smoke | done, not accepted | 5.87 / 6.98 | 0.069 / 0.097 | FAIL / under 2.0 | down [-0.317, -0.7891, -0.5261] (build +z in the print frame) | scipy_edt_fallback |
| B1 | 2a0c61de61d3 | pass3 | done, not accepted | 5.87 / 7.15 | 0.086 / 0.095 | PASS / under 2.0 | down [-0.317, -0.7891, -0.5261] (build +z in the print frame) | scipy_edt_fallback |
| B1 | 2a0c61de61d3 | pass3_smoke | done, not accepted | 5.87 / 6.96 | 0.086 / 0.134 | PASS / under 2.0 | down [-0.317, -0.7891, -0.5261] (build +z in the print frame) | scipy_edt_fallback |
| B2 | 3b39fa59fc82 | pass1 | accepted | 2.81 / 3.22 | 0.443 / 0.380 | PASS / 2.0 ok | down [-0.5502, -0.5742, -0.6062] (build +z in the print frame) | scipy_edt_fallback |
| B2 | 3b39fa59fc82 | pass1_smoke | done, not accepted | 2.81 / 2.86 | 0.443 / 0.411 | PASS / under 2.0 | down [-0.5502, -0.5742, -0.6062] (build +z in the print frame) | scipy_edt_fallback |
| B2 | bfc3db3c9579 | pass2 | done, not accepted | 2.49 / 2.52 | 0.016 / 0.016 | PASS / under 2.0 | down [-0.5502, -0.5742, -0.6062] (build +z in the print frame) | scipy_edt_fallback |
| B2 | bfc3db3c9579 | pass2_smoke | done, not accepted | 2.49 / 2.52 | 0.016 / 0.016 | PASS / under 2.0 | down [-0.5502, -0.5742, -0.6062] (build +z in the print frame) | scipy_edt_fallback |
| B2 | 5e8294acd351 | pass3 | done, not accepted | 2.49 / 2.52 | 0.018 / 0.018 | FAIL / under 2.0 | down [-0.5502, -0.5742, -0.6062] (build +z in the print frame) | scipy_edt_fallback |
| B2 | 5e8294acd351 | pass3_smoke | done, not accepted | 2.49 / 2.52 | 0.018 / 0.018 | FAIL / under 2.0 | down [-0.5502, -0.5742, -0.6062] (build +z in the print frame) | scipy_edt_fallback |
| B3 | 9e0e9092efd7 | p2m_smoke | accepted | 15.98 / 16.06 | 0.506 / 0.467 | PASS / 2.0 ok | down [0.9474, -0.025, -0.3191] (build +z in the print frame) | scipy_edt_fallback |
| B3 | cf9d9c6ba595 | pass1 | accepted | 8.63 / 14.04 | 2.776 / 0.486 | PASS / 2.0 ok | down [0.9474, -0.025, -0.3191] (build +z in the print frame) | scipy_edt_fallback |
| B3 | cf9d9c6ba595 | pass1_smoke | accepted | 8.63 / 14.93 | 2.776 / 1.964 | PASS / 2.0 ok | down [0.9474, -0.025, -0.3191] (build +z in the print frame) | scipy_edt_fallback |
| B3 | 7dd7594bf4cf | pass2 | accepted | 15.98 / 16.01 | 0.506 / 0.363 | PASS / 2.0 ok | down [0.9474, -0.025, -0.3191] (build +z in the print frame) | scipy_edt_fallback |
| B3 | 7dd7594bf4cf | pass2_smoke | accepted | 15.98 / 16.11 | 0.506 / 0.440 | PASS / 2.0 ok | down [0.9474, -0.025, -0.3191] (build +z in the print frame) | scipy_edt_fallback |
| B3 | 269ea73706bd | pass3 | accepted | 18.77 / 18.86 | 0.350 / 0.288 | PASS / 2.0 ok | down [0.9474, -0.025, -0.3191] (build +z in the print frame) | scipy_edt_fallback |
| B3 | 269ea73706bd | pass3_smoke | accepted | 18.77 / 19.09 | 0.350 / 0.224 | PASS / 2.0 ok | down [0.9474, -0.025, -0.3191] (build +z in the print frame) | scipy_edt_fallback |
| B7 | 2e61e7424bda | pass1 | accepted | 4.21 / 4.92 | 0.669 / 0.305 | PASS / 2.0 ok | down [-0.822, -0.022, -0.569] (build +z in the print frame) | scipy_edt_fallback |
| B7 | 2e61e7424bda | pass1_smoke | accepted | 4.21 / 4.80 | 0.669 / 0.332 | PASS / 2.0 ok | down [-0.822, -0.022, -0.569] (build +z in the print frame) | scipy_edt_fallback |
| B7 | 41bd7bb4e5f1 | pass2 | done, not accepted | 3.77 / 4.20 | 0.110 / 0.103 | FAIL / under 2.0 | down [-0.822, -0.022, -0.569] (build +z in the print frame) | scipy_edt_fallback |
| B7 | 41bd7bb4e5f1 | pass2_smoke | done, not accepted | 3.77 / 4.11 | 0.110 / 0.104 | FAIL / under 2.0 | down [-0.822, -0.022, -0.569] (build +z in the print frame) | scipy_edt_fallback |
| B7 | 1bc0a9619e18 | pass3 | accepted | 3.77 / 4.18 | 0.117 / 0.110 | PASS / 2.0 ok | down [-0.822, -0.022, -0.569] (build +z in the print frame) | scipy_edt_fallback |
| B7 | 1bc0a9619e18 | pass3_smoke | accepted | 3.77 / 4.09 | 0.117 / 0.110 | PASS / 2.0 ok | down [-0.822, -0.022, -0.569] (build +z in the print frame) | scipy_edt_fallback |
| M1 | eb7ee8212f09 | pass1 | done, not accepted | 2.20 / 2.76 | 0.045 / 0.049 | PASS / 2.0 ok | down [0.564, 0.542, -0.623] (build +z in the print frame) | scipy_edt_fallback |
| M1 | eb7ee8212f09 | pass1_smoke | done, not accepted | 2.20 / 2.68 | 0.045 / 0.056 | PASS / 2.0 ok | down [0.564, 0.542, -0.623] (build +z in the print frame) | scipy_edt_fallback |
| M1 | 5ea2dfd0ddbf | pass2_smoke | done, not accepted | 2.07 / 2.46 | 0.046 / 0.052 | FAIL / under 2.0 | down [0.564, 0.542, -0.623] (build +z in the print frame) | scipy_edt_fallback |
| M3 | 9314a848df32 | pass1 | done, not accepted | 2.13 / 2.75 | 0.035 / 0.037 | PASS / 2.0 ok | down [-0.5559, -0.5269, -0.6429] (build +z in the print frame) | scipy_edt_fallback |
| M3 | 9314a848df32 | pass1_smoke | done, not accepted | 2.13 / 2.57 | 0.035 / 0.036 | PASS / 2.0 ok | down [-0.5559, -0.5269, -0.6429] (build +z in the print frame) | scipy_edt_fallback |
| M3 | 6996af8a3465 | pass2_smoke | hold_released_fail | 2.00 / 1.93 | 0.048 / 0.050 | FAIL / under 2.0 | down [-0.5559, -0.5269, -0.6429] (build +z in the print frame) | scipy_edt_fallback |
| M7 | - | pass1 | stalled or queued (it  18 beta    8 J   1.2846 vol 0.0490 (dil 0.2960 g -0.007) grey 10.0% ch 0.100 worst cra) | - / - | - / - | - | down None (build +z in the print frame) | - |
| M7 | dba95529cadd | pass1_smoke | accepted | 1.56 / 1.78 | 0.038 / 0.033 | PASS / 2.0 ok | down [-0.002, 0.032, -0.9995] (build +z in the print frame) | scipy_edt_fallback |
| M7 | - | pass1_smoke_h08 | stalled or queued (it   5 beta    8 J   2.0634 vol 0.1551 (dil 0.4786 g -0.198) grey 21.1% ch 0.100 worst cor) | - / - | - / - | - | down None (build +z in the print frame) | - |
| M7 | - | pass1_smoke_mg | stalled or queued (it   3 beta    4 J   9.4060 vol 0.0677 (dil 0.2561 g -0.151) grey 21.0% ch 0.100 worst cra) | - / - | - / - | - | down None (build +z in the print frame) | - |
| M7 | 6edc03d408f6 | pass2_smoke | hold_released_fail | 1.47 / 1.50 | 0.016 / - | FAIL / under 2.0 | down [-0.002, 0.032, -0.9995] (build +z in the print frame) | scipy_edt_fallback |
| T0 | 982f8aef894b | p2m_smoke | accepted | 3.70 / 3.92 | 0.079 / 0.072 | PASS / 2.0 ok | down [0.3229, 0.5618, -0.7617] (build +z in the print frame) | scipy_edt_fallback |
| T0 | fa0c9cb10b45 | pass1 | done, not accepted | 3.96 / 4.05 | 0.455 / 0.565 | PASS / 2.0 ok | down [0.3229, 0.5618, -0.7617] (build +z in the print frame) | scipy_edt_fallback |
| T0 | fa0c9cb10b45 | pass1_smoke | done, not accepted | 3.96 / 4.23 | 0.455 / 0.512 | PASS / 2.0 ok | down [0.3229, 0.5618, -0.7617] (build +z in the print frame) | scipy_edt_fallback |
| T0 | 7d7c9069ead3 | pass1_smoke_h08 | refused | 3.96 / - | - / - | - | down [0.3229, 0.5618, -0.7617] (build +z in the print frame) | scipy_edt_fallback |
| T0 | 48194441851a | pass2 | accepted | 3.70 / 3.97 | 0.079 / 0.065 | PASS / 2.0 ok | down [0.3229, 0.5618, -0.7617] (build +z in the print frame) | scipy_edt_fallback |
| T0 | 48194441851a | pass2_smoke | accepted | 3.70 / 3.92 | 0.079 / 0.072 | PASS / 2.0 ok | down [0.3229, 0.5618, -0.7617] (build +z in the print frame) | scipy_edt_fallback |
| T2 | c9112eb6a545 | pass1 | accepted | 3.95 / 4.08 | 8.998 / 8.707 | PASS / 2.0 ok | down [-0.4129, 0.4929, -0.7659] (build +z in the print frame) | scipy_edt_fallback |
| T2 | c9112eb6a545 | pass1_smoke | accepted | 3.95 / 4.49 | 8.998 / 3.348 | PASS / 2.0 ok | down [-0.4129, 0.4929, -0.7659] (build +z in the print frame) | scipy_edt_fallback |
| T2 | 8a1ef0d9775e | pass2 | done, not accepted | 3.69 / 4.05 | 0.065 / 0.052 | PASS / under 2.0 | down [-0.4129, 0.4929, -0.7659] (build +z in the print frame) | scipy_edt_fallback |
| T2 | 8a1ef0d9775e | pass2_smoke | done, not accepted | 3.69 / 3.97 | 0.065 / 0.049 | PASS / under 2.0 | down [-0.4129, 0.4929, -0.7659] (build +z in the print frame) | scipy_edt_fallback |
| core | d2d327ebbea6 | p2m_smoke | done, not accepted | 81.49 / 82.66 | 2.230 / 4.682 | FAIL / under 2.0 | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| core | 64a69f746aff | pass1 | done, not accepted | 68.59 / 70.70 | 1.408 / 2.717 | FAIL / under 2.0 | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| core | 64a69f746aff | pass1_b | done, not accepted | 68.59 / 69.35 | 1.408 / 2.054 | FAIL / under 2.0 | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| core | 64a69f746aff | pass1_smoke | done, not accepted | 68.59 / 75.35 | 1.408 / 2.456 | FAIL / under 2.0 | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| core | - | pass1_smoke_v1 | stalled or queued (layout: beta 16 done: eroded design 81 bodies, main 34.1%; drawn bodies outside the main b) | - / - | - / - | - | down None (build +z in the print frame) | - |
| core | a3a021aa1c37 | pass2 | done, not accepted | 82.43 / 79.48 | 2.198 / 2.157 | FAIL / under 2.0 | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| core | d2d327ebbea6 | pass2_smoke | done, not accepted | 81.49 / 82.66 | 2.230 / 4.682 | FAIL / under 2.0 | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| core | 31d5fe21b7e7 | pass3 | done, not accepted | 83.02 / 82.65 | 1.533 / 1.042 | FAIL / under 2.0 | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| core | 31d5fe21b7e7 | pass3_smoke | done, not accepted | 83.02 / 82.55 | 1.533 / 4.677 | FAIL / under 2.0 | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| cradle | - | pass1 | stalled or queued (it   3 beta    4 J   9.9998 vol 0.0230 (dil 0.1021 g +0.141) grey  6.1% ch 0.100 worst cra) | - / - | - / - | - | down None (build +z in the print frame) | - |
| cradle | 4695131081f3 | pass1_smoke | hold_released_fail | 3.46 / 4.62 | 0.059 / 0.043 | FAIL / under 2.0 | down [-1.0, 0.0, 0.0] (build +z in the print frame) | scipy_edt_fallback |
| cradle | 57a3c0b36fb9 | pass2_smoke | hold_released_fail | 6.21 / 6.48 | 0.140 / 0.527 | FAIL / under 2.0 | down [-1.0, 0.0, 0.0] (build +z in the print frame) | scipy_edt_fallback |
| head | cd1ed373bee2 | pass1 | accepted | 8.33 / 8.95 | 0.273 / 0.123 | PASS / 2.0 ok | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| head | cd1ed373bee2 | pass1_smoke | accepted | 8.33 / 11.06 | 0.273 / 0.089 | PASS / 2.0 ok | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| head | 358671de14d5 | pass2 | done, not accepted | 10.77 / 10.87 | 0.323 / 0.089 | FAIL / under 2.0 | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| head | 358671de14d5 | pass2_smoke | done, not accepted | 10.77 / 10.97 | 0.323 / 0.061 | FAIL / under 2.0 | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod1 | ac2c8ab074dc | pass1 | accepted | 4.05 / 5.53 | 0.312 / 0.190 | PASS / 2.0 ok | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod1 | ac2c8ab074dc | pass1_smoke | accepted | 4.05 / 5.40 | 0.312 / 0.188 | PASS / 2.0 ok | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod1 | - | pass1_smoke_h08 | stalled or queued (  support sockets: 3319 cells, 5506 nodes) | - / - | - / - | - | down None (build +z in the print frame) | - |
| pod1 | b202276921ee | pass2 | done, not accepted | 3.81 / 3.95 | 0.355 / 0.259 | FAIL / 2.0 ok | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod1 | b202276921ee | pass2_smoke | hold_released_fail | 3.81 / 3.86 | 0.355 / 0.383 | FAIL / 2.0 ok | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod2 | f59ce82b73ba | pass1 | done, not accepted | 4.06 / 5.46 | 0.200 / 0.148 | PASS / under 2.0 | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod2 | f59ce82b73ba | pass1_smoke | done, not accepted | 4.06 / 5.06 | 0.200 / 0.208 | PASS / 2.0 ok | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod2 | d62186347e3b | pass2 | done, not accepted | 3.80 / 3.95 | 0.348 / 0.210 | PASS / under 2.0 | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod2 | d62186347e3b | pass2_smoke | done, not accepted | 3.80 / 3.94 | 0.348 / 0.184 | PASS / under 2.0 | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
