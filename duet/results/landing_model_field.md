# Landing model field (F)

Each drone's worst landing height in cm over its case set, with the case, the check and the joint that fails first. Made by `duet/tests/landing_field_report.py` from `duet/results/landing_model_field_{scout,overseer}.json` (`duet/tests/landing_field.py`). Method and pick: `duet/LANDING_MODEL.md`. Every height F; < under the dynamic ladder (extrapolated through the origin), > over it.


## Failure values, quasi-static (today's form)

| Variant | Scout worst cm | Overseer worst cm |
|---|---|---|
| Today: QS single event, glue 10, bearing 40, layer 0.58 / 0.64, strength rate 1, rods never fail | 88.1 (one foot UB3 30 deg, socket moment, CH-HB) | 40.6 (one foot XB1 30 deg, socket moment, B1-CS+) |
| Glue 4 MPa | 25.7 (one foot UB3 30 deg, glue pull-out, R0-CR0) | 15.9 (tilt20 az225, glue pull-out, B7-B0) |
| Glue 6 MPa | 62.5 (one foot UB3 30 deg, glue pull-out, R0-CR0) | 25.5 (tilt20 az225, glue pull-out, B7-B0) |
| Glue 8 MPa | 88.1 (one foot UB3 30 deg, socket moment, CH-HB) | 40.6 (one foot XB1 30 deg, socket moment, B1-CS+) |
| Bearing 20 MPa | 31.3 (flat, socket moment, CH-HB) | 15.3 (tilt20 az315, socket moment, CMB-RB) |
| Bearing 30 MPa | 66.3 (one foot UB3 30 deg, socket moment, CH-HB) | 26.7 (tilt20 az45, socket moment, CMB-RB) |
| Bearing 50 MPa | 109.0 (one foot UB1 30 deg, socket moment, R0-M1) | 49.3 (one foot XB1 30 deg, socket moment, B1-CS+) |
| Layer factor 0.45 (CF 0.50) | 67.7 (one foot UB3 30 deg, socket moment, CH-HB) | 28.1 (tilt20 az45, socket moment, CMB-RB) |
| Layer factor 0.75 (CF 0.80) | 107.8 (one foot UB1 30 deg, socket moment, R0-M1) | 49.6 (corner XB7, socket moment, RC-T7) |
| Layer factor 1.0 (none) | 131.2 (one foot UB1 30 deg, socket moment, R0-M1) | 49.7 (one foot XB3 30 deg, pack strap, pack strap) |
| Layer rule max stress (not Tsai-Hill) | 88.2 (one foot UB3 30 deg, socket moment, CH-HB) | 40.8 (one foot XB1 30 deg, socket moment, B1-CS+) |
| No layer rule | 131.2 (one foot UB1 30 deg, socket moment, R0-M1) | 49.7 (one foot XB3 30 deg, pack strap, pack strap) |
| Rods can fail: bending | 50.9 (one foot UB7 30 deg, rod bending, P3-CS3) | 17.2 (one foot XB1 30 deg, rod bending, CML-B1) |
| Rods can fail: bending plus a buckled rod's bow | 33.0 (corner UB7, buckled rod, B5-B6) | 13.6 (tilt20 az135, buckled rod, P1-B2) |
| Rods fail at Euler buckling | 2.8 (flat, Euler buckling, T2-B1) | 0.5 (flat, Euler buckling, T7-T0) |
| Rods can fail, plus tube wall crush (c 0.10) | 33.0 (corner UB7, buckled rod, B5-B6) | 13.6 (tilt20 az135, buckled rod, P1-B2) |
| Tube wall crush, harsh (c 0.318) | 10.6 (flat, tube wall crush, R0-M5) | 1.8 (tilt20 az315, tube wall crush, P2-B4) |
| Strength impact rate 1.2 | 105.5 (one foot UB1 30 deg, socket moment, R0-M1) | 47.5 (one foot XB1 30 deg, socket moment, B1-CS+) |
| Strength impact rate 1.4 | 120.3 (one foot UB1 30 deg, socket moment, R0-M1) | 49.7 (one foot XB3 30 deg, pack strap, pack strap) |
| Repeat-landing knock-down 0.7 | 62.8 (one foot UB3 30 deg, socket moment, CH-HB) | 25.1 (tilt20 az45, socket moment, CMB-RB) |
| Glue bond length capped at 3 d | 88.1 (one foot UB3 30 deg, socket moment, CH-HB) | 15.9 (tilt20 az225, glue pull-out, B7-B0) |
| v2 capacities: glue 6, strength rate 1.2 (the pick) | 77.7 (one foot UB3 30 deg, glue pull-out, R0-CR0) | 36.4 (tilt20 az225, glue pull-out, B7-B0) |
| v2 with rods able to fail | 33.0 (corner UB7, buckled rod, B5-B6) | 13.6 (tilt20 az135, buckled rod, P1-B2) |
| v2 low: glue 4, bearing 30, rate 1.0 | 25.7 (one foot UB3 30 deg, glue pull-out, R0-CR0) | 15.9 (tilt20 az225, glue pull-out, B7-B0) |
| v2 high: glue 8, rate 1.4 | 120.3 (one foot UB1 30 deg, socket moment, R0-M1) | 49.7 (one foot XB3 30 deg, pack strap, pack strap) |

## Effective mass on one-node cases, quasi-static

| Variant | Scout worst cm | Overseer worst cm |
|---|---|---|
| m_eff, Today | 119.9 (flat, socket moment, R0-M1) | 40.8 (corner XB7, socket moment, RC-T7) |
| m_eff, Glue 4 MPa | 26.9 (corner UB1, glue pull-out, T2-B1) | 15.9 (tilt20 az225, glue pull-out, B7-B0) |
| m_eff, Rods can fail | 33.0 (corner UB7, buckled rod, B5-B6) | 13.6 (tilt20 az135, buckled rod, P1-B2) |
| m_eff, v2 capacities | 139.3 (tilt20 az180, glue pull-out, R0-CR0) | 36.4 (tilt20 az225, glue pull-out, B7-B0) |

## Tilt sets, quasi-static

| Variant | Scout worst cm | Overseer worst cm |
|---|---|---|
| tilt 10 deg, Today | 90.5 (one foot UB5 10 deg, socket moment, R0-M5) | 40.8 (corner XB7, socket moment, RC-T7) |
| tilt 10 deg, Glue 4 MPa | 23.3 (tilt10 az0, glue pull-out, R0-CR0) | 11.7 (tilt10 az225, glue pull-out, B7-B0) |
| tilt 10 deg, v2 capacities | 93.9 (one foot UB3 10 deg, glue pull-out, R0-CR0) | 44.0 (corner XB7, glue pull-out, HL+-P0) |
| tilt 10 deg, v2 with rods able to fail | 33.0 (corner UB7, buckled rod, B5-B6) | 10.2 (one foot XB2 10 deg, rod bending, CMR-B5) |
| tilt 30 deg, Today | 88.1 (one foot UB3 30 deg, socket moment, CH-HB) | 40.6 (one foot XB1 30 deg, socket moment, B1-CS+) |
| tilt 30 deg, Glue 4 MPa | 25.7 (one foot UB3 30 deg, glue pull-out, R0-CR0) | 13.7 (tilt30 az225, glue pull-out, B7-B0) |
| tilt 30 deg, v2 capacities | 77.7 (one foot UB3 30 deg, glue pull-out, R0-CR0) | 18.7 (tilt30 az0, glue pull-out, NA-B6) |
| tilt 30 deg, v2 with rods able to fail | 33.0 (corner UB7, buckled rod, B5-B6) | 17.2 (tilt30 az225, buckled rod, P1-B2) |
| tilt 45 deg, Today | 66.6 (one foot UB3 45 deg, socket moment, B3-CQ) | 35.4 (one foot NA 45 deg, socket moment, NA-T0) |
| tilt 45 deg, Glue 4 MPa | 22.7 (one foot UB2 45 deg, glue pull-out, P1-B1) | 17.6 (corner XB7, glue pull-out, HL+-P0) |
| tilt 45 deg, v2 capacities | 78.4 (one foot UB3 45 deg, socket moment, B3-CQ) | 37.5 (one foot XB3 45 deg, pack strap, pack strap) |
| tilt 45 deg, v2 with rods able to fail | 33.0 (corner UB7, buckled rod, B5-B6) | 12.9 (one foot XB2 45 deg, buckled rod, P1-B2) |

## Bumper impact-rate factor, quasi-static (today 1.5)

| Variant | Scout worst cm | Overseer worst cm |
|---|---|---|
| bumper rate 1.0, Today | 69.9 (one foot UB3 30 deg, socket moment, CH-HB) | 41.6 (one foot XB3 30 deg, pack strap, pack strap) |
| bumper rate 1.0, Glue 4 MPa | 24.3 (one foot UB3 30 deg, glue pull-out, R0-CR0) | 13.7 (tilt20 az225, glue pull-out, B7-B0) |
| bumper rate 1.0, v2 capacities | 59.5 (one foot UB3 30 deg, glue pull-out, R0-CR0) | 34.5 (tilt20 az225, glue pull-out, B7-B0) |
| bumper rate 1.0, v2 with rods able to fail | 29.4 (corner UB7, buckled rod, B5-B6) | 15.6 (one foot XB1 30 deg, rod bending, CML-B1) |
| bumper rate 1.25, Today | 79.0 (one foot UB3 30 deg, socket moment, CH-HB) | 40.4 (one foot XB1 30 deg, socket moment, B1-CS+) |
| bumper rate 1.25, Glue 4 MPa | 24.2 (one foot UB3 30 deg, glue pull-out, R0-CR0) | 14.5 (tilt20 az225, glue pull-out, B7-B0) |
| bumper rate 1.25, v2 capacities | 68.6 (one foot UB3 30 deg, glue pull-out, R0-CR0) | 37.0 (tilt20 az225, glue pull-out, B7-B0) |
| bumper rate 1.25, v2 with rods able to fail | 30.9 (corner UB7, buckled rod, B5-B6) | 15.8 (one foot XB1 30 deg, rod bending, CML-B1) |
| bumper rate 1.75, Today | 91.4 (one foot UB0 30 deg, socket moment, R0-M5) | 40.4 (one foot XB1 30 deg, socket moment, B1-CS+) |
| bumper rate 1.75, Glue 4 MPa | 24.7 (tilt20 az0, glue pull-out, R0-CR0) | 14.7 (tilt20 az270, glue pull-out, B7-B0) |
| bumper rate 1.75, v2 capacities | 85.0 (one foot UB3 30 deg, glue pull-out, R0-CR0) | 36.4 (tilt20 az225, glue pull-out, B7-B0) |
| bumper rate 1.75, v2 with rods able to fail | 35.4 (corner UB7, buckled rod, B5-B6) | 13.2 (tilt20 az135, buckled rod, P1-B2) |
| bumper rate 2.0, Today | 85.6 (one foot UB5 30 deg, socket moment, R0-M5) | 41.8 (one foot XB1 30 deg, socket moment, B1-CS+) |
| bumper rate 2.0, Glue 4 MPa | 21.7 (tilt20 az0, glue pull-out, R0-CR0) | 10.1 (tilt20 az225, glue pull-out, B7-B0) |
| bumper rate 2.0, v2 capacities | 90.2 (one foot UB3 30 deg, glue pull-out, R0-CR0) | 35.0 (tilt20 az225, glue pull-out, B7-B0) |
| bumper rate 2.0, v2 with rods able to fail | 38.0 (corner UB7, buckled rod, B5-B6) | 10.9 (tilt20 az180, buckled rod, P1-B2) |

## Dynamic with damping (zeta 0.05, mu 0.6, crush returns 50 %, concrete)

| Variant | Scout worst cm | Overseer worst cm |
|---|---|---|
| Today's failure values | 13.0 (tilt20 az180, socket moment, CH-HB) | 31.9 (one foot XB1 30 deg, socket moment, B1-CS+) |
| Glue 4 MPa | 9.2< (flat, glue pull-out, R0-CR0) | 7.2< (corner XB7, glue pull-out, T7-T0) |
| Glue 6 MPa | 13.0 (tilt20 az180, socket moment, CH-HB) | 18.7 (corner XB7, glue pull-out, T7-T0) |
| Glue 8 MPa | 13.0 (tilt20 az180, socket moment, CH-HB) | 31.2 (one foot XB1 30 deg, socket moment, B1-CS+) |
| Bearing 20 MPa | 3.2< (tilt20 az180, socket moment, CH-HB) | 20.7 (one foot XB1 30 deg, socket moment, B1-CS+) |
| Bearing 30 MPa | 7.1< (tilt20 az180, socket moment, CH-HB) | 27.6 (one foot XB1 30 deg, socket moment, B1-CS+) |
| Bearing 50 MPa | 26.2 (tilt20 az180, socket moment, CH-HB) | 36.2 (one foot XB1 30 deg, socket moment, B1-CS+) |
| Layer factor 0.45 (CF 0.50) | 7.5< (tilt20 az180, socket moment, CH-HB) | 28.1 (one foot XB1 30 deg, socket moment, B1-CS+) |
| Layer factor 0.75 (CF 0.80) | 28.2 (tilt20 az180, socket moment, CH-HB) | 36.5 (one foot XB1 30 deg, socket moment, B1-CS+) |
| Layer factor 1.0 (none) | 51.1 (tilt20 az180, socket moment, CH-HB) | 48.5 (tilt20 az0, pack strap, pack strap) |
| Layer rule max stress (not Tsai-Hill) | 13.1 (tilt20 az180, socket moment, CH-HB) | 32.6 (one foot XB1 30 deg, socket moment, B1-CS+) |
| No layer rule | 51.1 (tilt20 az180, socket moment, CH-HB) | 48.5 (tilt20 az0, pack strap, pack strap) |
| Rods can fail: bending | 13.0 (tilt20 az180, socket moment, CH-HB) | 31.9 (one foot XB1 30 deg, socket moment, B1-CS+) |
| Rods can fail: bending plus a buckled rod's bow | 13.0 (tilt20 az180, socket moment, CH-HB) | 31.9 (one foot XB1 30 deg, socket moment, B1-CS+) |
| Rods fail at Euler buckling | 12.0< (flat, Euler buckling, T2-B1) | 8.0< (flat, Euler buckling, B2-B3) |
| Rods can fail, plus tube wall crush (c 0.10) | 13.0 (tilt20 az180, socket moment, CH-HB) | 31.9 (one foot XB1 30 deg, socket moment, B1-CS+) |
| Tube wall crush, harsh (c 0.318) | 2.2< (tilt20 az180, tube wall crush, CH-HB) | 1.8< (tilt20 az45, tube wall crush, P1-B2) |
| Strength impact rate 1.2 | 23.1 (tilt20 az180, socket moment, CH-HB) | 35.5 (one foot XB1 30 deg, socket moment, B1-CS+) |
| Strength impact rate 1.4 | 34.9 (tilt20 az180, socket moment, CH-HB) | 39.4 (one foot XB1 30 deg, socket moment, B1-CS+) |
| Repeat-landing knock-down 0.7 | 6.2< (tilt20 az180, socket moment, CH-HB) | 26.7 (one foot XB1 30 deg, socket moment, B1-CS+) |
| Glue bond length capped at 3 d | 13.0 (tilt20 az180, socket moment, CH-HB) | 8.0< (one foot XB5 30 deg, glue pull-out, B7-B0) |
| v2 capacities: glue 6, strength rate 1.2 (the pick) | 23.1 (tilt20 az180, socket moment, CH-HB) | 28.5 (corner XB7, glue pull-out, T7-T0) |
| v2 with rods able to fail | 23.1 (tilt20 az180, socket moment, CH-HB) | 28.5 (corner XB7, glue pull-out, T7-T0) |
| v2 low: glue 4, bearing 30, rate 1.0 | 7.1< (tilt20 az180, socket moment, CH-HB) | 7.2< (corner XB7, glue pull-out, T7-T0) |
| v2 high: glue 8, rate 1.4 | 34.9 (tilt20 az180, socket moment, CH-HB) | 39.4 (one foot XB1 30 deg, socket moment, B1-CS+) |
| The pick, confirmed: every case dropped again at its worst height | 23.1 (tilt20 az180, socket moment, CH-HB) | 17.2 (tilt20 az135, glue pull-out, B7-B0) |

## Dynamic variants (the pick's failure values, on each drone's dynamic worst case)

| Variant | Scout worst cm | Overseer worst cm |
|---|---|---|
| base (zeta 0.05, mu 0.6, crush returns 50 %, concrete) | 23.1 (tilt20 az180) | 28.5 (corner XB7) |
| base, solved as the variants are | 20.9 (tilt20 az180, socket moment, CH-HB) | 28.5 (corner XB7, glue pull-out, T7-T0) |
| crush returns 30 % | 18.6 (tilt20 az180, socket moment, CH-HB) | 27.9 (corner XB7, glue pull-out, T7-T0) |
| crush returns 70 % | 22.1 (tilt20 az180, socket moment, CH-HB) | 28.4 (corner XB7, glue pull-out, T7-T0) |
| friction free | 15.9 (tilt20 az180, socket moment, CH-HB) | 28.6 (corner XB7, glue pull-out, T7-T0) |
| friction stick | 104.2 (tilt20 az180, glue pull-out, R0-CR0) | 27.9 (corner XB7, glue pull-out, T7-T0) |
| no Euler plateau | 15.6 (tilt20 az180, socket moment, CH-HB) | 3.4 (corner XB7, glue pull-out, T7-T0) |
| soft ground (grass) | 21.3 (tilt20 az180, socket moment, CH-HB) | 57.8 (corner XB7, glue pull-out, T7-T0) |
| zeta 0.02 | 22.1 (tilt20 az180, socket moment, CH-HB) | 109.0 (corner XB7, glue pull-out, T7-T0) |
| zeta 0.10 | 21.5 (tilt20 az180, socket moment, CH-HB) | 13.9 (corner XB7, glue pull-out, T7-T0) |

## Dynamic variants on the worst landing case (the Overseer's worst case is a side hit)

| Variant | Scout worst cm | Overseer worst cm |
|---|---|---|
| base (zeta 0.05, mu 0.6, crush returns 50 %, concrete) | n/a | 33.7 (one foot XB1 30 deg) |
| friction free | n/a | 25.4 (one foot XB1 30 deg, glue pull-out, B6-B7) |
| friction stick | n/a | 20.9 (one foot XB1 30 deg, socket moment, B1-CS+) |
| zeta 0.02 | n/a | 30.6 (one foot XB1 30 deg, socket moment, B1-CS+) |
| zeta 0.10 | n/a | 31.8 (one foot XB1 30 deg, socket moment, B1-CS+) |

## Bumpers B against B_alt, Scout

B: hex dome R32 H12, infill 0.3; B_alt: hex column a14 H11, infill 0.3

| Model | B worst cm | B_alt worst cm | Pick |
|---|---|---|---|
| The pick: v2, every case screened dynamically, 3 worst solved | 96.9 (tilt20 az180, socket moment, CH-HB) | 223.5 (tilt20 az135, socket moment, P1-B2) | B_alt |
| The pick, confirmed: every case dropped again at its worst height | 96.9 (tilt20 az180, socket moment, CH-HB) | 102.0 (one foot UB4 30 deg, socket moment, P2-B4) | B_alt |
| QS, Today | 202.5 (one foot UB5 30 deg, socket moment, R0-M5) | 231.6 (one foot UB5 30 deg, socket moment, R0-M5) | B_alt |
| QS, Glue 4 MPa | 22.7 (tilt20 az315, glue pull-out, R0-CR0) | 10.7 (tilt20 az90, glue pull-out, P1-B1) | B |
| QS, Rods can fail | 15.3 (one foot UB0 30 deg, buckled rod, T4-B5) | 11.7 (one foot UB0 30 deg, buckled rod, T4-B5) | B |
| QS, Rods can fail, plus tube wall crush (c 0.10) | 15.3 (one foot UB0 30 deg, buckled rod, T4-B5) | 11.7 (one foot UB0 30 deg, buckled rod, T4-B5) | B |
| QS, v2 capacities | 300.5 (one foot UB5 30 deg, socket moment, R0-M5) | 46.0 (tilt20 az225, glue pull-out, T4-B3) | B |
| QS, v2 with rods able to fail | 15.3 (one foot UB0 30 deg, buckled rod, T4-B5) | 11.7 (one foot UB0 30 deg, buckled rod, T4-B5) | B |
| QS, v2 low | 22.7 (tilt20 az315, glue pull-out, R0-CR0) | 10.7 (tilt20 az90, glue pull-out, P1-B1) | B |
| QS, bumper rate 1.0, Today | 210.9 (one foot UB5 30 deg, socket moment, R0-M5) | 147.6 (tilt20 az225, socket moment, B2-B3) | B |
| QS, bumper rate 1.0, v2 capacities | 279.8 (one foot UB5 30 deg, socket moment, R0-M5) | 147.6 (tilt20 az225, socket moment, B2-B3) | B |
| QS, bumper rate 2.0, Today | 205.1 (one foot UB5 30 deg, socket moment, R0-M5) | 198.8 (one foot UB5 30 deg, socket moment, R0-M5) | B |
| QS, bumper rate 2.0, v2 capacities | 281.1 (one foot UB5 30 deg, socket moment, R0-M5) | 42.5 (tilt20 az270, glue pull-out, T4-B3) | B |
| Dynamic, Today (two worst QS cases) | 272.7 (one foot UB1 30 deg) | 246.4 (one foot UB5 30 deg) | B |
| Dynamic, v2 capacities (two worst QS cases) | 293.9 (one foot UB5 30 deg) | 318.6 (one foot UB5 30 deg) | B_alt |

## Bumpers B against B_alt, Overseer

B: hex column a14 H21, infill 0.2; B_alt: hex column a13 H23, infill 0.22

| Model | B worst cm | B_alt worst cm | Pick |
|---|---|---|---|
| The pick: v2, every case screened dynamically, 3 worst solved | 25.2 (tilt20 az135, glue pull-out, B7-B0) | 23.6 (flat, pack strap, pack strap) | B |
| The pick, confirmed: every case dropped again at its worst height | 25.2 (tilt20 az135, glue pull-out, B7-B0) | 23.6 (flat, pack strap, pack strap) | B |
| QS, Today | 49.2 (one foot XB3 30 deg, pack strap, pack strap) | 58.4 (one foot XB3 30 deg, pack strap, pack strap) | B_alt |
| QS, Glue 4 MPa | 25.7 (tilt20 az225, glue pull-out, B7-B0) | 28.1 (tilt20 az225, glue pull-out, B7-B0) | B_alt |
| QS, Rods can fail | 13.6 (tilt20 az135, buckled rod, P1-B2) | 8.4 (tilt20 az135, buckled rod, P1-B2) | B |
| QS, Rods can fail, plus tube wall crush (c 0.10) | 13.6 (tilt20 az135, buckled rod, P1-B2) | 8.4 (tilt20 az135, buckled rod, P1-B2) | B |
| QS, v2 capacities | 49.2 (one foot XB3 30 deg, pack strap, pack strap) | 58.4 (one foot XB3 30 deg, pack strap, pack strap) | B_alt |
| QS, v2 with rods able to fail | 13.6 (tilt20 az135, buckled rod, P1-B2) | 8.4 (tilt20 az135, buckled rod, P1-B2) | B |
| QS, v2 low | 25.7 (tilt20 az225, glue pull-out, B7-B0) | 28.1 (tilt20 az225, glue pull-out, B7-B0) | B_alt |
| QS, bumper rate 1.0, Today | 41.1 (one foot XB3 30 deg, pack strap, pack strap) | 47.5 (one foot XB3 30 deg, pack strap, pack strap) | B_alt |
| QS, bumper rate 1.0, v2 capacities | 41.1 (one foot XB3 30 deg, pack strap, pack strap) | 47.5 (one foot XB3 30 deg, pack strap, pack strap) | B_alt |
| QS, bumper rate 2.0, Today | 57.7 (one foot XB3 30 deg, pack strap, pack strap) | 70.2 (one foot XB3 30 deg, pack strap, pack strap) | B_alt |
| QS, bumper rate 2.0, v2 capacities | 57.7 (one foot XB3 30 deg, pack strap, pack strap) | 70.2 (one foot XB3 30 deg, pack strap, pack strap) | B_alt |
| Dynamic, Today (two worst QS cases) | n/a | n/a |  |
| Dynamic, v2 capacities (two worst QS cases) | n/a | n/a |  |

## Dynamic ladders, Scout (today's failure values)

| Case | QS cm | Heights cm | Peak utilisation | Dynamic cm |
|---|---|---|---|---|
| flat | 119.9 | 12, 20, 32, 50, 80, 130 | 0.57, 0.68, 0.78, 0.96, 1.16, 1.43 | 55.2 |
| tilt20 az180 | 120.8 | 12, 20, 32, 50, 80, 130 | 0.97, 1.15, 1.34, 1.69, 2.07, 2.56 | 13.0 |
| tilt20 az270 | 122.3 | 12, 20, 32, 50, 80, 130 | 0.39, 0.46, 0.57, 0.66, 0.84, 1.06 | 114.7 |
| one foot UB3 30 deg | 88.1 | 12, 20, 32, 50, 80, 130 | 0.81, 0.91, 1.09, 1.26, 1.58, 2.33 | 25.7 |
| one foot UB5 30 deg | 90.7 | 12, 20, 32, 50, 80, 130 | 0.53, 0.44, 0.57, 0.68, 0.76, 1.51 | 94.8 |
| corner UB5 | 131.6 | 12, 20, 32, 50, 80, 130 | 0.49, 0.65, 0.80, 0.86, 1.82, 2.71 | 53.9 |

## Dynamic ladders, Overseer (today's failure values)

| Case | QS cm | Heights cm | Peak utilisation | Dynamic cm |
|---|---|---|---|---|
| flat | 93.2 | 8, 14, 24, 40, 65, 105 | 0.58, 0.66, 0.71, 0.85, 1.01, 1.13 | 63.8 |
| tilt20 az0 | 72.3 | 8, 14, 24, 40, 65, 105 | 0.64, 0.64, 0.66, 0.91, 1.16, 1.38 | 48.5 |
| tilt20 az45 | 79.4 | 8, 14, 24, 40, 65, 105 | 0.56, 0.46, 0.54, 0.60, 1.00, 1.50 | 64.7 |
| one foot XB1 30 deg | 40.6 | 8, 14, 24, 40, 65, 105 | 0.42, 0.45, 0.53, 1.43, 1.81, 2.26 | 31.9 |
| one foot XB5 30 deg | 40.7 | 8, 14, 24, 40, 65, 105 | 0.43, 0.46, 0.53, 1.43, 1.81, 2.25 | 31.9 |
| corner XB7 | 40.8 | 8, 14, 24, 40, 65, 105 | 0.42, 0.53, 0.67, 0.84, 1.05, 1.32 | 58.4 |
