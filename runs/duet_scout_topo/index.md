# Duet Scout topology runs (Spark's v2 engine, duet/topo)

Updated 2026-12-04 00:48 UTC by duet/scout/topo_index.py. Setups: duet/scout/topo/<pass>/<part>/ (topo_prep.py); runs: duet/scout/topo_run.py. Mass drawn = the part as designed today; worst index = topo/build.py strength on the same grid and cases (lower is stronger). Gate = nox/solid_check.py on the exact file (erode 0.9) / again at erode 1.0 (no wall under 2.0); pass 4 adds the twin's mirrored print file and a centre-line part's surface off its own mirror (M). Pass 4 accepts at equal mass: gate, 2.0 wall, mirror, index no weaker than drawn, mass at most drawn + 10 %. Passes 5 and 6: the print file gated as the engine wrote it in its print pose (bed, or bed and mirror for one of a pair), mass at most 1.10 x max(drawn, the drawn part at the 2.6 wall rule: ref); an interface-bound part (nodes, pods, LED clips) at equal mass with ref; head, cradle and core are one-sided by design (their drawn parts read 14.4, 12.5 and 6.8 mm off their own mirror, M), so their mirror offset is reported, not gated. Pass 6 is step 23's core, node R0 and node B3, and the cradle and B1 set up again.

| part | setup hash | pass | status | mass g drawn / topo | worst index drawn / topo | gate | print axis | fmm path |
|---|---|---|---|---|---|---|---|---|
| B0 | caf413e6a4d4 | pass1 | done, not accepted | 2.79 / 3.22 | 0.252 / 0.227 | FAIL / under 2.0 | down [-0.605, -0.661, -0.444] (build +z in the print frame) | scipy_edt_fallback |
| B0 | caf413e6a4d4 | pass1_smoke | done, not accepted | 2.79 / 3.26 | 0.252 / 0.290 | FAIL / under 2.0 | down [-0.605, -0.661, -0.444] (build +z in the print frame) | scipy_edt_fallback |
| B0 | 163b2018f7c6 | pass2 | done, not accepted | 2.47 / 2.51 | 0.037 / 0.037 | PASS / under 2.0 | down [-0.605, -0.661, -0.444] (build +z in the print frame) | scipy_edt_fallback |
| B0 | 163b2018f7c6 | pass2_smoke | done, not accepted | 2.47 / 2.52 | 0.037 / 0.037 | PASS / under 2.0 | down [-0.605, -0.661, -0.444] (build +z in the print frame) | scipy_edt_fallback |
| B0 | 74fcf491e3c4 | pass3 | done, not accepted | 2.47 / 2.51 | 0.039 / 0.039 | PASS / under 2.0 | down [-0.605, -0.661, -0.444] (build +z in the print frame) | scipy_edt_fallback |
| B0 | 74fcf491e3c4 | pass3_smoke | done, not accepted | 2.47 / 2.52 | 0.039 / 0.039 | PASS / under 2.0 | down [-0.605, -0.661, -0.444] (build +z in the print frame) | scipy_edt_fallback |
| B0 | b46064146bd0 | pass5 | done, not accepted: weaker (0.075 vs drawn 0.012) | 2.47 / 3.12 | 0.012 / 0.075 | PASS / 2.0 ok / mirror print PASS | down [-0.605, -0.661, -0.444] (build +z in the print frame) | scipy_edt_fallback |
| B0 | b46064146bd0 | pass5_smoke | done, not accepted: weaker (0.074 vs drawn 0.012) | 2.47 / 3.12 | 0.012 / 0.074 | PASS / 2.0 ok / mirror print PASS | down [-0.605, -0.661, -0.444] (build +z in the print frame) | scipy_edt_fallback |
| B0 | bbd7d14c490c | pass6_smoke | done, not accepted: weaker (0.089 vs drawn 0.01) | 2.47 / 3.14 | 0.010 / 0.089 | PASS / 2.0 ok / mirror print PASS | down [-0.605, -0.661, -0.444] (build +z in the print frame) | scipy_edt_fallback |
| B0 | bbd7d14c490c | pass6_smoke_h110 | done, not accepted: weaker (0.084 vs drawn 0.01) | 2.47 / 3.15 | 0.010 / 0.084 | PASS / 2.0 ok / mirror print PASS | down [-0.605, -0.661, -0.444] (build +z in the print frame) | scipy_edt_fallback |
| B1 | - | pass1 | stalled or queued (it   3 beta    4 J  13.6267 vol 0.1708 (dil 0.3683 g +0.255) grey 34.7% ch 0.100 worst cra) | - / - | - / - | - | down None (build +z in the print frame) | - |
| B1 | 4b38b92705c3 | pass1_smoke | done, not accepted | 6.29 / 7.90 | 0.524 / 0.470 | PASS / under 2.0 | down [-0.142, -0.8471, -0.5121] (build +z in the print frame) | scipy_edt_fallback |
| B1 | dd271f1715b6 | pass2_smoke | done, not accepted | 5.87 / 6.98 | 0.069 / 0.097 | FAIL / under 2.0 | down [-0.317, -0.7891, -0.5261] (build +z in the print frame) | scipy_edt_fallback |
| B1 | 2a0c61de61d3 | pass3 | done, not accepted | 5.87 / 7.15 | 0.086 / 0.095 | PASS / under 2.0 | down [-0.317, -0.7891, -0.5261] (build +z in the print frame) | scipy_edt_fallback |
| B1 | 2a0c61de61d3 | pass3_smoke | done, not accepted | 5.87 / 6.96 | 0.086 / 0.134 | PASS / under 2.0 | down [-0.317, -0.7891, -0.5261] (build +z in the print frame) | scipy_edt_fallback |
| B1 | fb931930d043 | pass4 | done, not accepted: mirrored print FAIL (gate) (2.0 wall); weaker (0.103 vs drawn 0.082) | 5.87 / 8.01 | 0.082 / 0.103 | PASS / 2.0 ok / mirror print FAIL (under 2.0) | down [-0.317, -0.7891, -0.5261] (build +z in the print frame) | scipy_edt_fallback |
| B1 | fb931930d043 | pass4_smoke | done, not accepted: mirrored print FAIL (gate) (2.0 wall); weaker (0.1 vs drawn 0.082) | 5.87 / 7.88 | 0.082 / 0.100 | PASS / 2.0 ok / mirror print FAIL (under 2.0) | down [-0.317, -0.7891, -0.5261] (build +z in the print frame) | scipy_edt_fallback |
| B1 | 68f1dddb8b77 | pass5 | done, not accepted: weaker (0.113 vs drawn 0.098) | 5.87 / 8.07 | 0.098 / 0.113 | PASS / 2.0 ok / mirror print PASS | down [-0.317, -0.7891, -0.5261] (build +z in the print frame) | scipy_edt_fallback |
| B1 | 68f1dddb8b77 | pass5_smoke | done, not accepted: weaker (0.113 vs drawn 0.098) | 5.87 / 7.84 | 0.098 / 0.113 | PASS / 2.0 ok / mirror print PASS | down [-0.317, -0.7891, -0.5261] (build +z in the print frame) | scipy_edt_fallback |
| B1 | 410505d64933 | pass6 | accepted | 5.87 / 8.20 | 0.096 / 0.088 | PASS / 2.0 ok / mirror print PASS | down [-0.317, -0.7891, -0.5261] (build +z in the print frame) | scipy_edt_fallback |
| B1 | 410505d64933 | pass6_smoke | accepted | 5.87 / 8.04 | 0.096 / 0.084 | PASS / 2.0 ok / mirror print PASS | down [-0.317, -0.7891, -0.5261] (build +z in the print frame) | scipy_edt_fallback |
| B2 | 3b39fa59fc82 | pass1 | accepted | 2.81 / 3.22 | 0.443 / 0.380 | PASS / 2.0 ok | down [-0.5502, -0.5742, -0.6062] (build +z in the print frame) | scipy_edt_fallback |
| B2 | 3b39fa59fc82 | pass1_smoke | done, not accepted | 2.81 / 2.86 | 0.443 / 0.411 | PASS / under 2.0 | down [-0.5502, -0.5742, -0.6062] (build +z in the print frame) | scipy_edt_fallback |
| B2 | bfc3db3c9579 | pass2 | done, not accepted | 2.49 / 2.52 | 0.016 / 0.016 | PASS / under 2.0 | down [-0.5502, -0.5742, -0.6062] (build +z in the print frame) | scipy_edt_fallback |
| B2 | bfc3db3c9579 | pass2_smoke | done, not accepted | 2.49 / 2.52 | 0.016 / 0.016 | PASS / under 2.0 | down [-0.5502, -0.5742, -0.6062] (build +z in the print frame) | scipy_edt_fallback |
| B2 | 5e8294acd351 | pass3 | done, not accepted | 2.49 / 2.52 | 0.018 / 0.018 | FAIL / under 2.0 | down [-0.5502, -0.5742, -0.6062] (build +z in the print frame) | scipy_edt_fallback |
| B2 | 5e8294acd351 | pass3_smoke | done, not accepted | 2.49 / 2.52 | 0.018 / 0.018 | FAIL / under 2.0 | down [-0.5502, -0.5742, -0.6062] (build +z in the print frame) | scipy_edt_fallback |
| B2 | dd673abee0da | pass5 | done, not accepted: weaker (0.055 vs drawn 0.017) | 2.49 / 3.13 | 0.017 / 0.055 | PASS / 2.0 ok / mirror print PASS | down [-0.5502, -0.5742, -0.6062] (build +z in the print frame) | scipy_edt_fallback |
| B2 | dd673abee0da | pass5_smoke | done, not accepted: weaker (0.055 vs drawn 0.017) | 2.49 / 3.13 | 0.017 / 0.055 | PASS / 2.0 ok / mirror print PASS | down [-0.5502, -0.5742, -0.6062] (build +z in the print frame) | scipy_edt_fallback |
| B2 | 379cb0fa8cc2 | pass6_smoke | done, not accepted: weaker (0.053 vs drawn 0.017) | 2.49 / 3.15 | 0.017 / 0.053 | PASS / 2.0 ok / mirror print PASS | down [-0.5502, -0.5742, -0.6062] (build +z in the print frame) | scipy_edt_fallback |
| B2 | 379cb0fa8cc2 | pass6_smoke_h110 | done, not accepted: weaker (0.053 vs drawn 0.017) | 2.49 / 3.16 | 0.017 / 0.053 | PASS / 2.0 ok / mirror print PASS | down [-0.5502, -0.5742, -0.6062] (build +z in the print frame) | scipy_edt_fallback |
| B3 | 9e0e9092efd7 | p2m_smoke | accepted | 15.98 / 16.06 | 0.506 / 0.467 | PASS / 2.0 ok | down [0.9474, -0.025, -0.3191] (build +z in the print frame) | scipy_edt_fallback |
| B3 | cf9d9c6ba595 | pass1 | accepted | 8.63 / 14.04 | 2.776 / 0.486 | PASS / 2.0 ok | down [0.9474, -0.025, -0.3191] (build +z in the print frame) | scipy_edt_fallback |
| B3 | cf9d9c6ba595 | pass1_smoke | accepted | 8.63 / 14.93 | 2.776 / 1.964 | PASS / 2.0 ok | down [0.9474, -0.025, -0.3191] (build +z in the print frame) | scipy_edt_fallback |
| B3 | 7dd7594bf4cf | pass2 | accepted | 15.98 / 16.01 | 0.506 / 0.363 | PASS / 2.0 ok | down [0.9474, -0.025, -0.3191] (build +z in the print frame) | scipy_edt_fallback |
| B3 | 7dd7594bf4cf | pass2_smoke | accepted | 15.98 / 16.11 | 0.506 / 0.440 | PASS / 2.0 ok | down [0.9474, -0.025, -0.3191] (build +z in the print frame) | scipy_edt_fallback |
| B3 | 269ea73706bd | pass3 | accepted | 18.77 / 18.86 | 0.350 / 0.288 | PASS / 2.0 ok | down [0.9474, -0.025, -0.3191] (build +z in the print frame) | scipy_edt_fallback |
| B3 | 269ea73706bd | pass3_smoke | accepted | 18.77 / 19.09 | 0.350 / 0.224 | PASS / 2.0 ok | down [0.9474, -0.025, -0.3191] (build +z in the print frame) | scipy_edt_fallback |
| B3 | 36df82634416 | pass4 | done, not accepted: weaker (0.325 vs drawn 0.319) | 18.77 / 18.71 | 0.319 / 0.325 | PASS / 2.0 ok / off mirror 0.078 mm | down [0.9477, 0.0, -0.3192] (build +z in the print frame) | scipy_edt_fallback |
| B3 | 36df82634416 | pass4_smoke | done, not accepted: weaker (0.36 vs drawn 0.319) | 18.77 / 18.80 | 0.319 / 0.360 | PASS / 2.0 ok / off mirror 0.206 mm | down [0.9477, 0.0, -0.3192] (build +z in the print frame) | scipy_edt_fallback |
| B3 | 0b54f4f0f6ef | pass6 | done, not accepted: weaker (1.455 vs drawn 1.223) | 8.68 / 11.03 | 1.223 / 1.455 | PASS / 2.0 ok / off mirror 0.073 mm | down [0.9477, 0.0, -0.3192] (build +z in the print frame) | scipy_edt_fallback |
| B3 | 0b54f4f0f6ef | pass6_h110 | accepted | 8.68 / 12.15 | 1.223 / 0.979 | PASS / 2.0 ok / off mirror 0.049 mm | down [0.9477, 0.0, -0.3192] (build +z in the print frame) | scipy_edt_fallback |
| B3 | 0b54f4f0f6ef | pass6_smoke | done, not accepted: gate FAIL; wall under 2.0 | 8.68 / 10.31 | 1.223 / 0.177 | FAIL / under 2.0 / off mirror 0.059 mm | down [0.9477, 0.0, -0.3192] (build +z in the print frame) | scipy_edt_fallback |
| B7 | 2e61e7424bda | pass1 | accepted | 4.21 / 4.92 | 0.669 / 0.305 | PASS / 2.0 ok | down [-0.822, -0.022, -0.569] (build +z in the print frame) | scipy_edt_fallback |
| B7 | 2e61e7424bda | pass1_smoke | accepted | 4.21 / 4.80 | 0.669 / 0.332 | PASS / 2.0 ok | down [-0.822, -0.022, -0.569] (build +z in the print frame) | scipy_edt_fallback |
| B7 | 41bd7bb4e5f1 | pass2 | done, not accepted | 3.77 / 4.20 | 0.110 / 0.103 | FAIL / under 2.0 | down [-0.822, -0.022, -0.569] (build +z in the print frame) | scipy_edt_fallback |
| B7 | 41bd7bb4e5f1 | pass2_smoke | done, not accepted | 3.77 / 4.11 | 0.110 / 0.104 | FAIL / under 2.0 | down [-0.822, -0.022, -0.569] (build +z in the print frame) | scipy_edt_fallback |
| B7 | 1bc0a9619e18 | pass3 | accepted | 3.77 / 4.18 | 0.117 / 0.110 | PASS / 2.0 ok | down [-0.822, -0.022, -0.569] (build +z in the print frame) | scipy_edt_fallback |
| B7 | 1bc0a9619e18 | pass3_smoke | accepted | 3.77 / 4.09 | 0.117 / 0.110 | PASS / 2.0 ok | down [-0.822, -0.022, -0.569] (build +z in the print frame) | scipy_edt_fallback |
| B7 | - | pass4 | stalled or queued (it  32 beta    4 J   9.9998 vol 0.0934 (dil 0.3021 g +1.652) grey 26.3% ch 0.000 worst cor) | - / - | - / - | - | down None (build +z in the print frame) | - |
| B7 | 0d3919b3a7f2 | pass4_smoke | accepted | 3.77 / 4.75 | 0.133 / 0.092 | PASS / 2.0 ok / off mirror 0.047 mm | down [-0.8222, 0.0, -0.5692] (build +z in the print frame) | scipy_edt_fallback |
| B7 | 8c662ef98572 | pass5 | accepted | 3.77 / 4.73 | 0.120 / 0.092 | PASS / 2.0 ok / off mirror 0.064 mm | down [-0.8222, 0.0, -0.5692] (build +z in the print frame) | scipy_edt_fallback |
| B7 | 8c662ef98572 | pass5_smoke | accepted | 3.77 / 4.75 | 0.120 / 0.082 | PASS / 2.0 ok / off mirror 0.078 mm | down [-0.8222, 0.0, -0.5692] (build +z in the print frame) | scipy_edt_fallback |
| LEDL1 | - | pass5 | running (it  44 beta    8 J   9.9999 vol 0.0101 (dil 0.2147 g +0.620) grey  1.2% ch 0.000 worst lea) | - / - | - / - | - | down None (build +z in the print frame) | - |
| LEDL1 | 4ce50f6b041a | pass5_smoke | accepted | 1.69 / 2.00 | 0.317 / 0.227 | PASS / 2.0 ok / mirror print PASS | down [-1.0, 0.0, 0.0] (build +z in the print frame) | scipy_edt_fallback |
| LEDL2 | - | pass5 | running (it  32 beta    4 J   9.9999 vol 0.0514 (dil 0.2278 g +0.900) grey 13.2% ch 0.000 worst lea) | - / - | - / - | - | down None (build +z in the print frame) | - |
| LEDL2 | aa087cb166e2 | pass5_smoke | accepted | 1.69 / 2.00 | 0.317 / 0.221 | PASS / 2.0 ok / mirror print PASS | down [-1.0, 0.0, 0.0] (build +z in the print frame) | scipy_edt_fallback |
| M1 | eb7ee8212f09 | pass1 | done, not accepted | 2.20 / 2.76 | 0.045 / 0.049 | PASS / 2.0 ok | down [0.564, 0.542, -0.623] (build +z in the print frame) | scipy_edt_fallback |
| M1 | eb7ee8212f09 | pass1_smoke | done, not accepted | 2.20 / 2.68 | 0.045 / 0.056 | PASS / 2.0 ok | down [0.564, 0.542, -0.623] (build +z in the print frame) | scipy_edt_fallback |
| M1 | 5ea2dfd0ddbf | pass2_smoke | done, not accepted | 2.07 / 2.46 | 0.046 / 0.052 | FAIL / under 2.0 | down [0.564, 0.542, -0.623] (build +z in the print frame) | scipy_edt_fallback |
| M1 | 608c9a7d70ae | pass5 | accepted | 2.07 / 2.74 | 0.060 / 0.058 | PASS / 2.0 ok / mirror print PASS | down [0.564, 0.542, -0.623] (build +z in the print frame) | scipy_edt_fallback |
| M1 | 608c9a7d70ae | pass5_smoke | accepted | 2.07 / 2.75 | 0.060 / 0.055 | PASS / 2.0 ok / mirror print PASS | down [0.564, 0.542, -0.623] (build +z in the print frame) | scipy_edt_fallback |
| M3 | 9314a848df32 | pass1 | done, not accepted | 2.13 / 2.75 | 0.035 / 0.037 | PASS / 2.0 ok | down [-0.5559, -0.5269, -0.6429] (build +z in the print frame) | scipy_edt_fallback |
| M3 | 9314a848df32 | pass1_smoke | done, not accepted | 2.13 / 2.57 | 0.035 / 0.036 | PASS / 2.0 ok | down [-0.5559, -0.5269, -0.6429] (build +z in the print frame) | scipy_edt_fallback |
| M3 | 6996af8a3465 | pass2_smoke | hold_released_fail | 2.00 / 1.93 | 0.048 / 0.050 | FAIL / under 2.0 | down [-0.5559, -0.5269, -0.6429] (build +z in the print frame) | scipy_edt_fallback |
| M3 | ac805670382d | pass5_smoke | done, not accepted: weaker (0.075 vs drawn 0.056) | 2.00 / 2.70 | 0.056 / 0.075 | PASS / 2.0 ok / off mirror 0.069 mm | down [-0.6541, 0.0, -0.7564] (build +z in the print frame) | scipy_edt_fallback |
| M3 | ac805670382d | pass5_smoke_h110 | done, not accepted: weaker (0.075 vs drawn 0.056) | 2.00 / 2.70 | 0.056 / 0.075 | PASS / 2.0 ok / off mirror 0.054 mm | down [-0.6541, 0.0, -0.7564] (build +z in the print frame) | scipy_edt_fallback |
| M7 | - | pass1 | stalled or queued (it  18 beta    8 J   1.2846 vol 0.0490 (dil 0.2960 g -0.007) grey 10.0% ch 0.100 worst cra) | - / - | - / - | - | down None (build +z in the print frame) | - |
| M7 | dba95529cadd | pass1_smoke | accepted | 1.56 / 1.78 | 0.038 / 0.033 | PASS / 2.0 ok | down [-0.002, 0.032, -0.9995] (build +z in the print frame) | scipy_edt_fallback |
| M7 | - | pass1_smoke_h08 | stalled or queued (it   5 beta    8 J   2.0634 vol 0.1551 (dil 0.4786 g -0.198) grey 21.1% ch 0.100 worst cor) | - / - | - / - | - | down None (build +z in the print frame) | - |
| M7 | - | pass1_smoke_mg | stalled or queued (it   3 beta    4 J   9.4060 vol 0.0677 (dil 0.2561 g -0.151) grey 21.0% ch 0.100 worst cra) | - / - | - / - | - | down None (build +z in the print frame) | - |
| M7 | 6edc03d408f6 | pass2_smoke | hold_released_fail | 1.47 / 1.50 | 0.016 / - | FAIL / under 2.0 | down [-0.002, 0.032, -0.9995] (build +z in the print frame) | scipy_edt_fallback |
| M7 | - | pass5 | running (it  60 beta    8 J   5.1862 vol 0.0068 (dil 0.1406 g +0.955) grey  1.0% ch 0.000 worst cor) | - / - | - / - | - | down None (build +z in the print frame) | - |
| M7 | a6a104c6afc4 | pass5_smoke | accepted | 1.47 / 1.98 | - / 0.039 | PASS / 2.0 ok / off mirror 0.033 mm | down [-0.002, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| R0 | d464495ad696 | pass6_smoke | done, not accepted: weaker (0.466 vs drawn 0.315) | 5.38 / 7.10 | 0.315 / 0.466 | PASS / 2.0 ok / off mirror 0.059 mm | down [-0.1364, 0.0, -0.9906] (build +z in the print frame) | scipy_edt_fallback |
| R0 | d464495ad696 | pass6_smoke_h110 | done, not accepted: weaker (0.466 vs drawn 0.315) | 5.38 / 7.10 | 0.315 / 0.466 | PASS / 2.0 ok / off mirror 0.056 mm | down [-0.1364, 0.0, -0.9906] (build +z in the print frame) | scipy_edt_fallback |
| T0 | 982f8aef894b | p2m_smoke | accepted | 3.70 / 3.92 | 0.079 / 0.072 | PASS / 2.0 ok | down [0.3229, 0.5618, -0.7617] (build +z in the print frame) | scipy_edt_fallback |
| T0 | fa0c9cb10b45 | pass1 | done, not accepted | 3.96 / 4.05 | 0.455 / 0.565 | PASS / 2.0 ok | down [0.3229, 0.5618, -0.7617] (build +z in the print frame) | scipy_edt_fallback |
| T0 | fa0c9cb10b45 | pass1_smoke | done, not accepted | 3.96 / 4.23 | 0.455 / 0.512 | PASS / 2.0 ok | down [0.3229, 0.5618, -0.7617] (build +z in the print frame) | scipy_edt_fallback |
| T0 | 7d7c9069ead3 | pass1_smoke_h08 | refused | 3.96 / - | - / - | - | down [0.3229, 0.5618, -0.7617] (build +z in the print frame) | scipy_edt_fallback |
| T0 | 48194441851a | pass2 | accepted | 3.70 / 3.97 | 0.079 / 0.065 | PASS / 2.0 ok | down [0.3229, 0.5618, -0.7617] (build +z in the print frame) | scipy_edt_fallback |
| T0 | 48194441851a | pass2_smoke | accepted | 3.70 / 3.92 | 0.079 / 0.072 | PASS / 2.0 ok | down [0.3229, 0.5618, -0.7617] (build +z in the print frame) | scipy_edt_fallback |
| T0 | - | pass4 | stalled or queued (it 149 beta   32 J  10.0000 vol 0.0308 (dil 0.2945 g +1.757) grey  2.2% ch 0.000 worst cor) | - / - | - / - | - | down None (build +z in the print frame) | - |
| T0 | 4c7d084b2f23 | pass4_smoke | accepted | 3.70 / 4.78 | - / 0.062 | PASS / 2.0 ok / mirror print PASS | down [0.3229, 0.5618, -0.7617] (build +z in the print frame) | scipy_edt_fallback |
| T0 | b99200d9427d | pass5 | accepted | 3.70 / 4.75 | 0.097 / 0.064 | PASS / 2.0 ok / mirror print PASS | down [0.3229, 0.5618, -0.7617] (build +z in the print frame) | scipy_edt_fallback |
| T0 | b99200d9427d | pass5_smoke | accepted | 3.70 / 4.78 | 0.097 / 0.064 | PASS / 2.0 ok / mirror print PASS | down [0.3229, 0.5618, -0.7617] (build +z in the print frame) | scipy_edt_fallback |
| T2 | c9112eb6a545 | pass1 | accepted | 3.95 / 4.08 | 8.998 / 8.707 | PASS / 2.0 ok | down [-0.4129, 0.4929, -0.7659] (build +z in the print frame) | scipy_edt_fallback |
| T2 | c9112eb6a545 | pass1_smoke | accepted | 3.95 / 4.49 | 8.998 / 3.348 | PASS / 2.0 ok | down [-0.4129, 0.4929, -0.7659] (build +z in the print frame) | scipy_edt_fallback |
| T2 | 8a1ef0d9775e | pass2 | done, not accepted | 3.69 / 4.05 | 0.065 / 0.052 | PASS / under 2.0 | down [-0.4129, 0.4929, -0.7659] (build +z in the print frame) | scipy_edt_fallback |
| T2 | 8a1ef0d9775e | pass2_smoke | done, not accepted | 3.69 / 3.97 | 0.065 / 0.049 | PASS / under 2.0 | down [-0.4129, 0.4929, -0.7659] (build +z in the print frame) | scipy_edt_fallback |
| T2 | c42199e68ce4 | pass4 | done, not accepted: mirrored print FAIL (gate) (2.0 wall) | 3.69 / 4.75 | 0.077 / 0.051 | PASS / 2.0 ok / mirror print FAIL (under 2.0) | down [-0.4129, 0.4929, -0.7659] (build +z in the print frame) | scipy_edt_fallback |
| T2 | c42199e68ce4 | pass4_smoke | done, not accepted: mirrored print FAIL (gate) (2.0 wall) | 3.69 / 4.79 | 0.077 / 0.051 | PASS / 2.0 ok / mirror print FAIL (under 2.0) | down [-0.4129, 0.4929, -0.7659] (build +z in the print frame) | scipy_edt_fallback |
| T2 | eeec8d021af5 | pass5 | accepted | 3.69 / 4.77 | 0.073 / 0.053 | PASS / 2.0 ok / mirror print PASS | down [-0.4129, 0.4929, -0.7659] (build +z in the print frame) | scipy_edt_fallback |
| T2 | eeec8d021af5 | pass5_smoke | accepted | 3.69 / 4.80 | 0.073 / 0.053 | PASS / 2.0 ok / mirror print PASS | down [-0.4129, 0.4929, -0.7659] (build +z in the print frame) | scipy_edt_fallback |
| core | d2d327ebbea6 | p2m_smoke | done, not accepted | 81.49 / 82.66 | 2.230 / 4.682 | FAIL / under 2.0 | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| core | 64a69f746aff | pass1 | done, not accepted | 68.59 / 70.70 | 1.408 / 2.717 | FAIL / under 2.0 | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| core | 64a69f746aff | pass1_b | done, not accepted | 68.59 / 69.35 | 1.408 / 2.054 | FAIL / under 2.0 | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| core | 64a69f746aff | pass1_smoke | done, not accepted | 68.59 / 75.35 | 1.408 / 2.456 | FAIL / under 2.0 | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| core | - | pass1_smoke_v1 | stalled or queued (layout: beta 16 done: eroded design 81 bodies, main 34.1%; drawn bodies outside the main b) | - / - | - / - | - | down None (build +z in the print frame) | - |
| core | a3a021aa1c37 | pass2 | done, not accepted | 82.43 / 79.48 | 2.198 / 2.157 | FAIL / under 2.0 | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| core | d2d327ebbea6 | pass2_smoke | done, not accepted | 81.49 / 82.66 | 2.230 / 4.682 | FAIL / under 2.0 | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| core | 31d5fe21b7e7 | pass3 | done, not accepted | 83.02 / 82.65 | 1.533 / 1.042 | FAIL / under 2.0 | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| core | 31d5fe21b7e7 | pass3_smoke | done, not accepted | 83.02 / 82.55 | 1.533 / 4.677 | FAIL / under 2.0 | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| core | - | pass4 | stalled or queued (  load crash 35 g dir (+0.00 +0.00 -1.00) on UB3-UB1-UB5-UB7-UB6-UB4-UB2-UB0: no cell cent) | - / - | - / - | - | down None (build +z in the print frame) | - |
| core | 13f446fd2ecc | pass4_smoke | done, not accepted: gate FAIL; wall under 2.0; over the 180 bed | 83.02 / 90.85 | 1.533 / 1.532 | FAIL / under 2.0 / off mirror 7.344 mm | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| core | - | pass6_b | stalled or queued (it  26 beta    4 J   1.6808 vol 0.0939 (dil 0.1953 g +0.012) grey 15.6% ch 0.100 worst cra) | - / - | - / - | - | down None (build +z in the print frame) | - |
| core | db4c1e662aaa | pass6_c | done, not accepted: gate FAIL; wall under 2.0 | 72.99 / 81.40 | 2.944 / 0.845 | FAIL / under 2.0 / off mirror 11.078 mm | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| core | 0382b65d15c4 | pass6_smoke | done, not accepted: gate FAIL; wall under 2.0 | 72.99 / 82.85 | 3.036 / 0.640 | FAIL / under 2.0 / off mirror 11.214 mm | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| core | 4ea7b914ead2 | pass6_smoke_b | done, not accepted: gate FAIL; wall under 2.0 | 72.99 / 83.13 | 2.944 / 0.902 | FAIL / under 2.0 / off mirror 11.07 mm | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| cradle | - | pass1 | stalled or queued (it   3 beta    4 J   9.9998 vol 0.0230 (dil 0.1021 g +0.141) grey  6.1% ch 0.100 worst cra) | - / - | - / - | - | down None (build +z in the print frame) | - |
| cradle | 4695131081f3 | pass1_smoke | hold_released_fail | 3.46 / 4.62 | 0.059 / 0.043 | FAIL / under 2.0 | down [-1.0, 0.0, 0.0] (build +z in the print frame) | scipy_edt_fallback |
| cradle | 57a3c0b36fb9 | pass2_smoke | hold_released_fail | 6.21 / 6.48 | 0.140 / 0.527 | FAIL / under 2.0 | down [-1.0, 0.0, 0.0] (build +z in the print frame) | scipy_edt_fallback |
| cradle | - | pass4_smoke | stalled or queued (layout: beta 16 done: eroded design 2 bodies, main 96.4%; drawn bodies outside the main bo) | - / - | - / - | - | down None (build +z in the print frame) | - |
| cradle | - | pass5 | stalled or queued (it  14 beta    4 J   5.1183 vol 0.0399 (dil 0.0997 g +0.213) grey  7.5% ch 0.100 worst nod) | - / - | - / - | - | down None (build +z in the print frame) | - |
| cradle | 6d0dc798277c | pass5_smoke | done, not accepted: gate FAIL; wall under 2.0 | 6.21 / 6.65 | 0.103 / 0.043 | FAIL / under 2.0 / off mirror 14.325 mm | down [0.0, -1.0, 0.0] (build +z in the print frame) | scipy_edt_fallback |
| cradle | 378975f1cdd2 | pass6 | done, not accepted: gate FAIL; wall under 2.0 | 6.21 / 6.45 | 0.189 / 0.118 | FAIL / under 2.0 / off mirror 14.405 mm | down [0.0, -1.0, 0.0] (build +z in the print frame) | scipy_edt_fallback |
| cradle | - | pass6_k5 | running (it  48 beta    8 J  10.0436 vol 0.0647 (dil 0.1412 g +0.774) grey  4.7% ch 0.100 worst nod) | - / - | - / - | - | down None (build +z in the print frame) | - |
| cradle | 378975f1cdd2 | pass6_smoke | hold_released_fail | 6.21 / 6.39 | 0.189 / 0.214 | FAIL / under 2.0 / off mirror 14.538 mm | down [0.0, -1.0, 0.0] (build +z in the print frame) | scipy_edt_fallback |
| head | cd1ed373bee2 | pass1 | accepted | 8.33 / 8.95 | 0.273 / 0.123 | PASS / 2.0 ok | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| head | cd1ed373bee2 | pass1_smoke | accepted | 8.33 / 11.06 | 0.273 / 0.089 | PASS / 2.0 ok | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| head | 358671de14d5 | pass2 | done, not accepted | 10.77 / 10.87 | 0.323 / 0.089 | FAIL / under 2.0 | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| head | 358671de14d5 | pass2_smoke | done, not accepted | 10.77 / 10.97 | 0.323 / 0.061 | FAIL / under 2.0 | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| head | 60acb5b12b12 | pass4 | done, not accepted: gate FAIL; wall under 2.0 | 10.77 / 10.84 | 0.341 / 0.106 | FAIL / under 2.0 / off mirror 23.452 mm | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| head | 60acb5b12b12 | pass4_smoke | done, not accepted: gate FAIL; wall under 2.0 | 10.77 / 11.00 | 0.341 / 0.073 | FAIL / under 2.0 / off mirror 23.382 mm | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| head | b8b52b88375c | pass5 | accepted | 10.77 / 11.47 | 0.288 / 0.103 | PASS / 2.0 ok / off mirror 12.713 mm | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| head | b8b52b88375c | pass5_smoke | accepted | 10.77 / 11.55 | 0.288 / 0.090 | PASS / 2.0 ok / off mirror 13.562 mm | down [0.0, 0.0, -1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod1 | ac2c8ab074dc | pass1 | accepted | 4.05 / 5.53 | 0.312 / 0.190 | PASS / 2.0 ok | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod1 | ac2c8ab074dc | pass1_smoke | accepted | 4.05 / 5.40 | 0.312 / 0.188 | PASS / 2.0 ok | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod1 | - | pass1_smoke_h08 | stalled or queued (  support sockets: 3319 cells, 5506 nodes) | - / - | - / - | - | down None (build +z in the print frame) | - |
| pod1 | b202276921ee | pass2 | done, not accepted | 3.81 / 3.95 | 0.355 / 0.259 | FAIL / 2.0 ok | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod1 | b202276921ee | pass2_smoke | hold_released_fail | 3.81 / 3.86 | 0.355 / 0.383 | FAIL / 2.0 ok | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod1 | bc51802fb7ee | pass5 | refused | 3.81 / - | 0.366 / - | - | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod1 | bc51802fb7ee | pass5_smoke | hold_released_fail | 3.81 / 3.96 | 0.366 / 2.160 | FAIL / under 2.0 / mirror print FAIL (under 2.0) | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod1 | cc56065fefac | pass6_h110 | done, not accepted: weaker (0.463 vs drawn 0.336) | 3.81 / 4.86 | 0.336 / 0.463 | PASS / 2.0 ok / mirror print PASS | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod1 | cc56065fefac | pass6_smoke | hold_released_fail | 3.81 / 4.19 | 0.336 / 0.503 | FAIL / under 2.0 / mirror print FAIL (under 2.0) | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod2 | f59ce82b73ba | pass1 | done, not accepted | 4.06 / 5.46 | 0.200 / 0.148 | PASS / under 2.0 | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod2 | f59ce82b73ba | pass1_smoke | done, not accepted | 4.06 / 5.06 | 0.200 / 0.208 | PASS / 2.0 ok | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod2 | d62186347e3b | pass2 | done, not accepted | 3.80 / 3.95 | 0.348 / 0.210 | PASS / under 2.0 | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod2 | d62186347e3b | pass2_smoke | done, not accepted | 3.80 / 3.94 | 0.348 / 0.184 | PASS / under 2.0 | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod2 | 416c570d553b | pass5 | refused | 3.80 / - | 0.170 / - | - | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod2 | 416c570d553b | pass5_smoke | hold_released_fail | 3.80 / 4.06 | 0.170 / 0.721 | FAIL / under 2.0 / mirror print FAIL (under 2.0) | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod2 | d1fef97b5fdc | pass6_h110 | done, not accepted: weaker (0.518 vs drawn 0.177) | 3.80 / 4.74 | 0.177 / 0.518 | PASS / 2.0 ok / mirror print PASS | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
| pod2 | d1fef97b5fdc | pass6_smoke | done, not accepted: weaker (0.576 vs drawn 0.177) | 3.80 / 4.26 | 0.177 / 0.576 | PASS / 2.0 ok / mirror print PASS | down [0.0, 0.0, 1.0] (build +z in the print frame) | scipy_edt_fallback |
