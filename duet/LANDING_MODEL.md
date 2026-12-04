# How landings are scored (REDO item 1, 4 Dec)

Spark, 4 Dec: "We need to stop comps comparing one or two structures I thought we are doing research and testing for each design
choice"; "This includes the shape of the bumpers as well". Every comparison on both drones is scored by the height each design
survives a landing, so this model is checked first: research on each of its choices, a broad tested field of model forms and
failure values on both V2 frames, a pick, and the coupons that settle what the research cannot.

Tags: P published or measured, M mesh, C CAD, E estimate, F frame model. Every height here is F unless tagged.

## In short

- Today's model (`duet/tests/landing.py`, v1): one quasi-static event, only printed parts fail, glue 10 MPa, bearing 40 MPa,
  layer factors 0.585 (PCTG) and 0.644 (PCTG-CF), strength rate 1.0, the bumper laws x 1.5 for impact. Scout 88.1 cm (one foot
  UB3 30 deg, socket moment CH-HB), Overseer 40.6 cm (one foot XB1 30 deg, socket moment B1-CS+) (F).
- Tried: 98 model variants on both drones plus 27 bumper runs (B against B_alt) (`duet/results/landing_model_field.md`,
  every one with its case and joint).
- Pick (DEFAULT): a dynamic solve with damping on every case, confirmed at the found height, glue 6 MPa, every strength x 1.2
  at impact, rods surviving (`--model v2`). Scout 23.1 cm (the tail-first slap whips the head boom, socket CH-HB), Overseer
  17.2 cm (a 20 deg tilt, glue pull-out at the bottom ring joint B7-B0) (F). Why: only the dynamic form sees the slap (Scout
  88.1 QS against 13.0 dynamic on today's values, F), it agrees with Spark's crashes (no rod breaks first), and on the Scout
  it holds against damping, give-back and ground stiffness.
- What flips: the bumper shape stops deciding anything (today's model picks B_alt on both drones by 14 and 19 %; under the
  pick the Scout's are 5 % apart and the Overseer's 7 % apart the other way, inside the solve's 10 %, F); the Scout's ranking
  moves to the head boom (REDO 7, 11); the glue in the Overseer's bottom ring (4, 18), the layer factor (8) become the biggest
  levers; a soft core mount (3) can only be judged dynamically.
- Only a coupon settles: the glue strength in a printed socket, the socket bearing and layer factor in a socket, the bumper's
  impact rate, the joints' strength at impact, and on one built frame the tilted-landing slap (a drop on the real floor) and the
  damping (a ring-down). `duet/coupons/landing_model/`.

## 1. The model today, choice by choice, against the sources

| Choice | Today | Sources say | Where today sits |
|---|---|---|---|
| Model form | one quasi-static event: every mass loaded by m g lambda along the fall, the first contacts held, the drone's whole energy into the frame | drop tests of small drones are matched by time-step (explicit) solves: 907 g quadrotor, peak load within 2.2 to 7.7 % (P, Zhang et al. 2021); Phantom 3, within about 20 % (P, McNeill et al. 2025). Certification drop tests are dynamic and measured (P, 14 CFR 27.725). A tilted drop slaps: the far side's second hit can be harder than the first (P, Bergmann and Ammerman 1991, Sandia) | the quasi-static form cannot see the slap or a boom's whip; no source validates it for a frame like these |
| Effective mass | the whole mass into the first contact, also on one foot | a one-point hit puts only m_eff = 1 / (1/m + (r x n) I^-1 (r x n)) into that point (P, Stronge 2000, Impact Mechanics); the rest goes into the turn, and comes back in the slap | today is conservative on the first hit, unconservative on the second |
| Glue (J-B Weld Original) | 10 MPa average shear | J-B Weld's own sheet: 7.2 MPa lap shear on steel, 27.3 MPa tensile (P, J-B Weld 2013). 3M 2216 on PC 8.1, on ABS 6.8 MPa, the plastic failing (P, 3M). Araldite on printed PLA 8.6 to 10.8, ABS 4.4 to 5.6 MPa (E from P loads, Polymers 17(6):768, 2025). Adhesives on printed PA12 let go at the interface at 3.7 to 5.0 MPa (P, Polymers 17(22):3020, 2025). Research rule 26: 4 to 8, design at 4 (E) | above the glue's own value on steel and above every printed-substrate source |
| Glue bond length | the whole depth carries the shear | shear lag puts the load in the first 3 to 8 mm of each end (E, research 3.4, Volkersen) | unconservative for deep sockets; tried capped at 3 d |
| Socket bearing | 40 MPa (side sigma d L, moment sigma d L^2 / 6) | pin bearing in a thick printed PLA or ABS plate 60 to 189 MPa (P, Khosravani et al. 2023); a 2 to 3 mm wall bursts in hoop first: PCTG 44 MPa in-plane over a hoop factor 1.25 to 1.7 is 26 to 35 MPa of mouth pressure (E, research rules 2 and 30) | between the two; a coupon |
| Layer factor | Tsai-Hill with Z / XY 0.585 (PCTG, 21 / 35.9) and 0.644 (PCTG-CF, 38 / 59) | slow tension: PCTG 0.75 to 0.80 (P, CNC Kitchen), Essentium PCTG 1.02, PCTG-Z 0.74 (P), PETG 0.58 at 245 C and 0.33 at 200 C (P, CNC Kitchen), Bambu PETG 0.81 (P); impact across layers 6 to 30 % of in-plane (P, CNC Kitchen notched PCTG, Bambu PETG unnotched) | mid-range for slow tension, above the impact numbers |
| Strength impact rate | 1.0 (none) | printed PETG: rate index m under 0.1, tensile +8.5 % from 10 to 75 mm/min (P, Vidakis et al. 2020), about 5 to 10 % per tenfold (E), so x 1.15 to 1.35 over the 3 to 4 decades from a test to a landing (E). PETG compression +15 %, TPU +23 % from 1.3 to 200 mm/min (P, Petousis et al. 2023). Epoxy pin-and-collar joints x 2.2 and anaerobic x 1.5 at 3 m/s (P, Brugo et al. 2023); epoxy lap joints up to about x 3 at very high rates (P, Srivastava, Shukla and Parameswaran 2000) | below every source |
| Bumper impact rate | the bumper laws x 1.5 | TPU +23 % over 150 x the rate (P, Petousis et al. 2023); printed TPU honeycombs carry higher stress at impact rates (17 to 52 per s, P, Bates, Farrow and Trask 2019), no single factor | high for the material alone; the seat drop coupon measures it |
| Carbon | never fails | 3 mm pultruded rod breaks at about 4.8 N m, the 6 x 4 roll-wrapped tube at about 10 N m (E from P, research rules 13 and 14); pultruded is weak in hoop and crush (P, Easy Composites). Euler buckling is elastic: the rod bows and springs back; it breaks only if the bow's bending stress gets there (E). Spark's crashes: the rods survive, the nodes crack (P, Spark) | matches the crashes for first failure; the margin to a rod breaking is worth reporting |
| Repeat landings | one event | flat PETG bars: 1e5 cycles at 58 % of UTS, no endurance limit (P, J. Compos. Sci. 5(3):76) | a knock-down of 0.7 tried (E) |
| Damping, friction, bumper give-back | none (quasi-static) | no source for printed and glued frames; 2 to 10 % is the usual structural range (E) | tried 0.02 to 0.10, friction free to stuck, give-back 30 to 70 % |
| Case set | flat, eight 20 deg tilts, the one-node corners, one foot first at 30 deg | a drone lands tilted from level to about 45 deg in a gust (E) | tried 10, 30 and 45 deg |

## 2. The field

`duet/tests/landing_field.py` runs every variant on both V2 frames (`duet/scout/scout_duet.frame.json`,
`duet/overseer/overseer_duet_topo.frame.json`, their assemblies). A quasi-static load path does not depend on the failure values,
so every capacity set is read off one recorded path per case (`landing_model.py` `qs_first_failure_multi`); the dynamic solve
records member forces over time, and every capacity set is read off the same runs. `duet/tests/landing_field_report.py` writes
the whole field: `duet/results/landing_model_field.md` (every variant, its case, check and joint) and the json for the page.

Model forms (`duet/tests/landing_model.py`):
- **qs**: today's path (impact.py's events, exact in lambda), first failure, height from the energy stored then.
- **qs m_eff**: the same, a one-node hit scaled by m_eff / m (Stronge 2000).
- **dyn**: the whole frame model stepped in time (implicit Newmark, gamma 0.55, 0.05 ms steps, substeps to 1/16): lumped masses,
  every member and seat spring, the bumper laws with crush give-back (half by default), the Euler plateau, gravity, a penalty
  floor with Coulomb friction (mu 0.6) under every dome crown, stiffness-proportional damping at 5 % of critical at the first
  elastic mode. No support is assumed: the drone turns about its first foot on its own inertia and slaps down. Each case is
  dropped from a ladder of heights (Scout 12 to 130 cm, Overseer 8 to 105 cm) and the peak utilisation is interpolated to 1 in
  the impact speed. Checked against the quasi-static path on the Scout's flat drop: the force through the feet into the frame
  matches the quasi-static deceleration within 3 to 10 % (82.6 against 77.5 g at 20 cm, 108.2 against 97.9 g at 35 cm, 120.4
  against 116.8 g at 55 cm, F), so the contact and bumper laws agree and what differs is the frame's own dynamics.

Failure values (each against today's, one at a time, then the candidates together): glue 4, 6, 8; bearing 20, 30, 50; layer
factor 0.45, 0.75, 1.0, the max-stress rule, none; rods able to fail (bending; bending plus a buckled rod's bow; Euler as failure;
tube wall crush at the socket mouth, two severities); strength rate 1.2, 1.4; a repeat-landing knock-down 0.7; the bond length
capped at 3 d. Case sets: tilts and one-foot at 10, 30, 45 deg. Bumper rate 1.0, 1.25, 1.75, 2.0 (today 1.5). Dynamic variants:
damping 0.02 and 0.10; friction free and stuck; give-back 30 and 70 %; soft ground (grass, 300 N/mm); no Euler plateau.

The key rows below; every row, with its case, check and joint, is in `duet/results/landing_model_field.md`. Heights in cm, F.
"Tail first" is the 20 deg tilt at az180. A "<" height is under the dynamic ladder's lowest drop (extrapolated).

| Variant | Scout | Overseer | What it moves in REDO.md |
|---|---|---|---|
| Today: QS, glue 10, bearing 40, layers 0.585 / 0.644, rate 1.0, rods survive | 88.1: one foot UB3, socket moment CH-HB | 40.6: one foot XB1, socket moment B1-CS+ | the ranking as it stands |
| QS, glue 4 | 25.7: one foot UB3, glue R0-CR0 | 15.9: tilt20, glue B7-B0 | 4 and 18 up (glue governs both) |
| QS, glue 6 | 62.5: glue R0-CR0 | 25.5: glue B7-B0 | 4, 18 up |
| QS, bearing 20 / 50 | 31.3 / 109.0: socket moment | 15.3 / 49.3: socket moment | 4 (wall) and 8 up |
| QS, no layer rule | 131.2: one foot UB1, R0-M1 | 49.7: one foot XB3, pack strap | 8 up; 9 up on the Overseer |
| QS, rods able to fail (bend plus a buckled bow) | 33.0: corner UB7, rod B5-B6 | 13.6: tilt20, rod P1-B2 | 2, 7, 15 up (carbon first) |
| QS, rods fail at Euler buckling | 2.8 | 0.5 | rejected: an elastic bow is not a break |
| QS, strength rate 1.2 / 1.4 | 105.5 / 120.3 | 47.5 / 49.7 | none (scales all) |
| QS, repeat-landing knock-down 0.7 | 62.8 | 25.1 | none (scales all) |
| QS, bond length capped at 3 d | 88.1 | 15.9: glue B7-B0 | 4: depth gains cap on the Overseer |
| QS, tilts at 10 / 45 deg | 90.5 / 66.6 | 40.8 / 35.4 | 11 (case set) |
| QS, bumper rate 1.0 / 2.0 (today 1.5) | 69.9 / 85.6 | 41.6 / 41.8 | 5 on the Scout only |
| QS, effective mass on one-node hits | 119.9: flat, R0-M1 | 40.8: corner XB7, RC-T7 | none |
| QS on the pick's values (the fast pass) | 77.7: one foot UB3, glue R0-CR0 | 36.4: tilt20, glue B7-B0 | 4, 18 |
| Dynamic, today's values (six ladder cases) | 13.0: tail first, socket moment CH-HB | 31.9: one foot XB1, socket moment B1-CS+ | 7 (head boom), 3, 11 |
| Dynamic, the pick's values (six ladder cases) | 23.1: tail first, socket moment CH-HB | 28.5: side hit on corner XB7, glue T7-T0 | |
| **The pick: confirmed, every case dropped again at that height** | **23.1: no other case breaks there** | **17.2: tilt20 az135, glue pull-out B7-B0** (az225 17.5, one foot XB2 20.2) | 7 (head boom), 3, 4, 18, 11 |
| Dynamic, the pick with rods able to fail (six ladder cases) | 23.1: same | 28.5: same | none: no rod breaks first |
| Dynamic, v2 low (glue 4, bearing 30, rate 1.0) / v2 high (glue 8, rate 1.4), six ladder cases | 7.1< / 34.9 | 7.2< / 39.4 | the pick's bracket |
| Dynamic, layer factor 0.45 / 1.0 | 7.5< / 51.1 | 28.1 / 48.5: pack strap | 8 up, ahead of 4 |
| Dynamic, bearing 20 / 50 | 3.2< / 26.2 | 20.7 / 36.2 | 4 (wall) |
| Dynamic, bond length capped at 3 d | 13.0 | 8.0<: one foot XB5, glue B7-B0 | 4 |
| Dynamic variants on the ladder's worst case: damping 0.02 / 0.10, give-back 30 / 70 %, grass | 22.1 / 21.5, 18.6 / 22.1, 21.3 (base solved the same way 20.9) | 109.0 / 13.9, 27.9 / 28.4, 57.8 (side hit XB7, glue T7-T0) | Scout: none. Overseer: its side hit is fragile, see below |
| Dynamic variants: friction free / stuck, no Euler plateau | 15.9 / 104.2, 15.6 | 28.6 / 27.9, 3.4 | the floor matters on the Scout: a coupon |
| Damping and friction on the Overseer's one-foot landing (one foot XB1, 33.7) | (its worst case is a landing) | damping 0.02 / 0.10: 30.6 / 31.8 (B1-CS+); friction free / stuck: 25.4 (glue B6-B7) / 20.9 (B1-CS+) | the Overseer's landing height holds against damping; the floor matters |

Bumpers B against B_alt (`duet/bumpers/print_v2/choice.json`) on the bumper study's own model (`duet/bumpers/v2land.py`,
sockets 1.5 x deep, so higher than the rows above):

| Model | Scout B / B_alt (dome R32 H12 / column a14 H11) | Overseer B / B_alt (column a14 H21 / column a13 H23) |
|---|---|---|
| Today (QS) | 202.5 / 231.6: B_alt by 14 % | 49.2 / 58.4: B_alt by 19 % |
| QS, glue 4 | 22.7 / 10.7: B | 25.7 / 28.1: B_alt |
| QS, rods able to fail | 15.3 / 11.7: B | 13.6 / 8.4: B |
| QS, the pick's values | 300.5 / 46.0: B | 49.2 / 58.4: B_alt |
| QS, bumper rate 1.0 / 2.0 on the pick's values | 279.8 / 147.6, 281.1 / 42.5: B | 41.1 / 47.5, 57.7 / 70.2: B_alt |
| **The pick (dynamic, every case, confirmed)** | **96.9 / 102.0: B_alt by 5 %** (B: tail-first slap, CH-HB; B_alt: one foot UB4, P2-B4) | **25.2 / 23.6: B by 7 %** (B: tilt20 az135, glue B7-B0; B_alt: flat, pack strap) |
| Over every bumper model tried (`landing_model_field.md`) | B 11, B_alt 4 | B 5, B_alt 8 |

## 3. The pick (DEFAULT, 4 Dec)

`--model v2` (`duet/tests/landing_model.py` `run_v2`, `CAP_V2`):
- **Form: dynamic with damping.** Every case in the set (flat, eight 20 deg tilts, every one-node corner, one foot first at
  30 deg) is dropped once in the time-step solve from one screen height (0.3 x the QS worst, 8 to 40 cm), and the three with the
  highest peak utilisation are solved to the height that breaks a joint. Then every case is dropped again at that height, and any
  other case that reaches 0.95 there is solved too, because the order of the cases changes with height (on the Scout's B_alt
  bumpers the first screen ran at 13.8 cm and missed two one-foot cases: 223.5 cm became 102.0; on the Overseer's frame the
  six-case ladder read 28.5 and every case at 28.5 found two tilts at 17.2 and 17.5, F). The QS pass on the same values comes
  first as the fast look. Settings: damping 5 % at the first mode, friction 0.6, crush give-back 50 %, concrete, Euler plateau
  on (all E).
- **Values:** glue 6 MPa (E), bearing 40 MPa (kept, E), Tsai-Hill layer factors 0.585 / 0.644 (kept), every printed and glue
  strength x 1.2 at impact (E), the bumper laws x 1.5 (kept, E). Rods survive, and the result with rods able to fail is reported
  beside it; the knock-down and the 3 d bond cap are reported, not applied.
- **Result:** Scout 23.1 cm (tail-first slap, head boom socket CH-HB), Overseer 17.2 cm (20 deg tilt at az135, glue pull-out
  at the bottom ring joint B7-B0) (F). Bracket from the sources' ends (v2 low, v2 high, on the six ladder cases): Scout 7.1 to
  34.9, Overseer 7.2 to 39.4 cm (F). The coupons narrow it.

Why:
1. **The form changes the answer more than any value, and only the dynamic form sees the slap.** With today's values the Scout
   reads 88.1 cm quasi-static and 13.0 cm dynamic (F). Dropped 20 deg tail first from 20 cm, the head boom joint CH-HB peaks at
   0.95 of its strength 35 ms after the first touch, when the nose slaps down, against 0.42 in the quasi-static model of the same
   drop (F, `duet/results/landing_model_slap.png`). Tilted cask drops show the same second hit (Bergmann and Ammerman 1991), and
   the small-drone drop literature validates time-step solves (Zhang et al. 2021, 2.2 to 7.7 %; McNeill et al. 2025, about 20 %),
   not quasi-static ones. On the Overseer the two forms agree on the case and joint under the pick's values (a 20 deg tilt,
   glue pull-out at B7-B0) and differ by more than 2 x (36.4 QS against 17.2 dynamic, F).
2. **On the Scout it holds against what cannot be measured cheaply.** Damping 0.02 to 0.10, give-back 30 to 70 % and grass move
   the Scout between 18.6 and 22.1 cm around 20.9 (F). Two things move it a lot: floor friction (free 15.9, stuck 104.2: a
   gripping foot stops the pivot) and the Euler plateau (15.6 without). Friction 0.6 is DEFAULT; the whole-frame drop on the
   landing floor settles it. **On the Overseer it is checked only in part.** The variants ran before the confirm pass found its
   worst case, on the ladder's worst (a 35 g side hit on corner node XB7, glue pull-out at T7-T0, 28.5 cm): that answer swings
   with the damping (zeta 0.02: 109.0, 0.10: 13.9 cm), the ground (grass 57.8) and the Euler plateau (3.4 without), while
   give-back and friction leave it within 2 % (F). The damping is stiffness-proportional (5 % at the first mode), which
   over-damps a struck node's local modes and so couples it harder to the frame (E, the likely reason); only a measured
   ring-down settles it (section 5). The one-foot landing (XB1, 33.7 cm, socket moment B1-CS+) holds against the damping (30.6
   at 0.02, 31.8 at 0.10) and moves with the floor's grip (free 25.4, stuck 20.9) (F). The confirmed worst case (tilt az135,
   17.2 cm) has not had its own damping and friction variants: open.
3. **It agrees with Spark's crashes; the quasi-static model with breakable rods does not.** Quasi-static, rods break first on
   both drones (Scout 33.0 at B5-B6, Overseer 13.6 at P1-B2); dynamic, no rod breaks first on the six ladder cases (23.1 and
   28.5 unchanged, F). His
   crashes crack nodes and leave the rods (P, Spark). So rods survive and their margin is reported.
4. **Glue 6:** J-B Weld's own lap shear is 7.2 MPa on steel (P, J-B Weld 2013); on printed substrates epoxies hold 3.7 to 10.8
   MPa (P, Polymers 2025 x 2; 3M 2216 on PC 8.1). 6 is mid-range; today's 10 is above the glue's own steel value.
5. **Rate 1.2:** printed PETG gains 5 to 10 % per tenfold rate (P, Vidakis et al. 2020), 1.15 to 1.35 over a test-to-landing
   span (E); epoxy joints gain 1.5 to 2.2 at 3 m/s (P, Brugo et al. 2023). 1.2 is the low end.
6. **Kept:** bearing 40 (between a 2 to 3 mm wall's hoop burst, 26 to 35 E, and thick-plate pin bearing, 60 to 189 P); the
   Tsai-Hill layer factors (inside the slow-tension sources; the max-stress rule gives the same within 1 %: 88.2 and 13.1 cm, F);
   the bumper rate 1.5 (Scout 69.9 to 85.6 over 1.0 to 2.0, Overseer 40.4 to 41.8, F: it matters on the Scout only).
7. **Not taken:** effective mass on one-node hits (it lifts the Scout's QS to 119.9 by shrinking the first hit, but that energy
   comes back in the slap, which the dynamic form carries); Euler buckling as failure (2.8 and 0.5 cm, F: a bow that springs
   back is not a break); the knock-down 0.7 (scales every design alike; a coupon sets it).

Alternatives weighed: QS on the pick's values (77.7 / 36.4: fast, 3.4 x and 2.1 x high); QS with rods able to fail (against
the crashes); dynamic on today's values (13.0 / 31.9: glue above source, no rate); dynamic on a few QS-chosen cases without the
confirm pass (missed the Overseer's worst, 28.5 against 17.2); v2 low and v2 high (the bracket).

## 4. What flips in REDO.md

- **1 (this):** dynamic with the v2 values, DEFAULT; `--model v2` until Spark switches the default.
- **5 (bumpers):** the landing model does not settle the shape on either drone. Today's model favours B_alt on both (Scout by
  14 %, Overseer by 19 %, F). Under the pick the Scout's two are 5 % apart (B 96.9, B_alt 102.0) and the Overseer's 7 % apart
  the other way (B 25.2, B_alt 23.6); both margins sit inside the dynamic solve's resolution (the ladder and the secant differ
  by 10 % on the same case, F), and the answer swings across the field (Scout: B in 11 of 15 models; Overseer: B in 5 of 13).
  The shape is a second-order lever for landing height: the Scout's height is the head boom's, the Overseer's the bottom
  ring's glue. Rank item 5 on the pick together with mass and print, and let the node drop coupon's measured rate decide
  close calls.
- **7 (Scout cage pattern), plus a new head boom line:** under the pick every Scout dynamic case fails at the head boom socket
  CH-HB in the slap (F). The member search must score the head boom's tie into the cage on the tail-first slap; today's model
  ranked the Scout on the one-foot case instead.
- **8 (material, layer factor):** the layer factor moves the Scout's dynamic height from 7.5 to 51.1 cm (F), more than any design
  change compared so far. Item 8 and its layer coupon move up, ahead of 4.
- **4 and 18 (socket depth, wall, finish), and a new Overseer bottom-ring line:** under the pick the Overseer fails by glue
  pull-out in its bottom ring (B7-B0 and B6-B7 on the 20 deg tilts, 17.2 and 17.5 cm, F), the same joint the QS screen
  names; the Scout by socket moment (CH-HB). The Overseer's bottom-ring sockets are its biggest lever. Capping the bond at
  3 d drops the Overseer to 8.0 cm dynamic (F), so depth's real gain is unknown until the 9 against 13.5 deep pull-out pair
  is broken. Item 4 waits for that coupon; it moves ahead of 2 for the Overseer.
- **3 (soft core mount):** the whip is a dynamic effect, so only the dynamic form can credit a compliant joint; any QS ranking of
  item 3 is void. It moves up with the pick.
- **11 (topology setups):** the Scout's topology cases need the tail-first slap; the QS cases understate CH-HB 2.3 x (0.95
  against 0.42 at 20 cm, F). Any topology or member search scored with the dynamic model needs the confirm pass (a few
  QS-chosen cases missed the Overseer's worst).
- **9 (pack strap):** dynamically the strap governs the Overseer's flat and tilts (48.5 to 64.7 cm, F) and its 45 deg one-foot
  case; it is the second limit, not the first. Up one place.
- **2, 7, 15 (carbon sections):** no rise for strength: no rod breaks first under the pick. Item 15's modulus test still matters
  (the dynamic answer depends on stiffness).
- **13 (Overseer head ties):** unchanged.

## 5. What only a coupon settles

| Value | Model's range | Coupon (`duet/coupons/landing_model/README.md`) | Maps to |
|---|---|---|---|
| Glue shear in a printed socket, J-B Weld, 3 mm rod and 6 x 4 tube | 4 to 10 MPa: the biggest lever in the field | pull-out, 3 + 3 + 3 specimens (rod 9 and 13.5 deep, tube 12 deep) | tau = F / (pi d L k), k 0.585; the 9 / 13.5 pair says whether the bond length caps at about 3 d |
| Socket bearing x layer factor, upright and lying | 20 to 50 MPa, 0.45 to 1.0 | side bend, 3 + 3 (rod) + 3 (tube) | sigma_b k = 6 W a / (d L^2) |
| Bumper impact rate | 1.0 to 2.0 | the print_v2 seat drop, then the node drop | r = 1.5 m g (h + x) / E_law(x) |
| Joint strength at impact, and the knock-down | rate 1.0 to 1.4, knock 0.7 to 1.0 | node drop, 3 per drone, staircase, then 10 drops at 70 % | sigma_b k rate = 6 M / (d L^2) at the break, over the side-bend value |
| The slap and the boom whip (dynamic vs quasi-static), and the floor's friction | Scout 13 (today's values) to 88 cm (QS); friction free to stuck 15.9 to 104.2 cm | one whole-frame tilted drop of the built V2 frame with ballast at the electronics' masses, 20 deg, from 5 cm up in 2.5 cm steps until a joint cracks or a rod slips, filmed at 240 fps | the height and joint against the pick's tilt20 case; within 30 % keeps the dynamic model |

| The frame's damping (the Overseer's side hit moves 8 x with it) | zeta 0.02 to 0.10 | ring-down, no print: hang the built frame on a string, tap one node, film the node at 240 fps (or record the ring with a phone's microphone), read the decay of the peaks | zeta = ln(a_n / a_{n+k}) / (2 pi k); sets the damping in `Dyn`, and whether the side hit or the one-foot landing governs the Overseer |

Rods surviving for first failure rests on Spark's crashes; the rod margin is reported, not gated, until a whole-frame drop says
otherwise.

## 6. Use

- `python3 duet/tests/landing.py <frame> <assembly> --model v2 [--qs-only] [--out f.json]` and the same flag on
  `duet/tests/landing_s.py`: the pick (QS screen on the v2 capacities, then the dynamic solve on the governing cases). The default
  stays `--model v1` (today's) until Spark switches it.
- `python3 duet/tests/landing_field.py <drone> qs|qscap|qsrest|dyn|dynvar|dynland|bump|bumpv2|confirm` reruns the field (run at most 2 at
  once, under `nice`, on a shared box); `landing_field_report.py` rewrites
  the tables. Times on this box with others running (M): QS stage 8 to 14 min a drone; dynamic ladders 14 min (Scout, about
  25 s a drop) and 27 min (Overseer, about 55 s a drop); one `--model v2` run about 15 min on the Scout (10 screening and solving, 5 confirming) and about 20 min on the
  Overseer (12 and 8).
- A coupon result goes into `landing_model.py` `CAP_V2` in one PR with its photo; rerun `qscap` (a minute or two a drone), and
  `dyn` if a value leaves the field's range.

## Sources

1. Zhang Y., Huang Y., Li Z., Liang K., Cao K., Guo Y., 2021. A simplified FE modeling strategy for the drop process simulation
   analysis of light and small drone. Aerospace 8(12):387. https://mdpi.com/2226-4310/8/12/387
2. McNeill et al., 2025. Modeling impact of drones on flat plates. Aerospace Science and Technology 161.
   https://publications.polymtl.ca/63288/1/2025_McNeill_Modeling_Impact_Drones_Flat_Plates.pdf
3. Jonkheijm L., Chen B. Y., Schuurman M. J., 2022. Predicting helicopter damage caused by a collision with an unmanned aerial
   system using explicit finite element analysis. AIAA SciTech 2022-1486. https://repository.tudelft.nl/file/File_6d0d1be6-3e8c-45ce-b94f-77736104a19f
4. 14 CFR 27.725, limit drop test (rotorcraft): drop height, effective weight W_e = W (h + (1 - L) d) / (h + d), measured load
   factor. https://www.law.cornell.edu/cfr/text/14/27.725
5. Bergmann V. L., Ammerman D. J., 1991. An analysis of parameters affecting slapdown of transportation packages. Sandia
   SAND90-2187. https://www.sandia.gov/research/publications/details/an-analysis-of-parameters-affecting-slapdown-of-transportation-packages-1991-06-01/
6. Stronge W. J., 2000. Impact Mechanics. Cambridge University Press (effective mass at a contact point; not reopened here).
7. J-B Weld, 2013. J-B Weld technical data sheet JBWTT0001 (lap shear 1040 psi on steel, ASTM D1002; tensile 3960 psi).
   https://forums.jag-lovers.com/uploads/short-url/i3iCJMfMdyz0YGIRlkk49IWNF3c.pdf
8. 3M Scotch-Weld 2216 B/A technical data sheet (research source 35). https://multimedia.3m.com/mws/media/153955O/3m-tm-scotch-weld-tm-epoxy-adhesive-2216-b-a.pdf
9. Polymers 17(6):768, 2025, Araldite epoxies on printed ABS and PLA (research source 46). https://www.mdpi.com/2073-4360/17/6/768
10. Polymers 17(22):3020, 2025, adhesives on MJF PA12, interface failure (research source 66). https://www.mdpi.com/2073-4360/17/22/3020
11. Vidakis N., Petousis M., Velidakis E., Liebscher M., Mechtcherine V., Tzounis L., 2020. On the strain rate sensitivity of FFF
    processed PLA, ABS, PETG, PA6 and PP. Polymers 12(12):2924. https://pmc.ncbi.nlm.nih.gov/articles/PMC7762116/
12. Petousis M., Ntintakis I., David C., Sagris D., Nasikas N. K., Korlos A., Moutsopoulou A., Vidakis N., 2023. A coherent
    assessment of the compressive strain rate response of PC, PETG, PMMA and TPU in MEX additive manufacturing. Polymers
    15(19):3926. https://www.ncbi.nlm.nih.gov/pmc/articles/PMC10574899/
13. Brugo T. M., Croccolo D., De Agostinis M., Fini S., Olmi G., Zucchelli A., 2023. On the impact strength of adhesive bonded
    pin-and-collar joints. International Journal of Adhesion and Adhesives 122:103334.
    https://cris.unibo.it/retrieve/c65e3b2a-fb3a-40c3-9184-4a021912a4d4/1-s2.0-S0143749623000131-main.pdf
14. Srivastava V., Shukla A., Parameswaran V., 2000. Experimental evaluation of the dynamic shear strength of adhesive-bonded lap
    joints. https://digitalcommons.uri.edu/mcise_facpubs/870
15. Bates S. R. G., Farrow I. R., Trask R. S., 2019. Compressive behaviour of 3D printed thermoplastic polyurethane honeycombs
    with graded densities. Materials and Design 162:130-142.
    https://research-information.bris.ac.uk/ws/files/183973872/1_s2.0_S0264127518308256_main.pdf
16. Khosravani M. R., Sadeghian H., Ayatollahi M. R., Reinicke T., 2023. Pin-bearing strength of AM polymer parts. Polymers
    15(7):1660 (research source 49). https://www.mdpi.com/2073-4360/15/7/1660/htm
17. CNC Kitchen, Essentium PCTG review; The influence of extrusion temperature on layer adhesion (research sources 17, 18).
    https://www.cnckitchen.com/blog/essentium-pctg-review
18. Essentium PCTG and PCTG-Z technical data sheets; Bambu Lab PETG Basic technical data sheet (research sources 1, 6, 7).
19. TAP Plastics, Rock West Composites, DragonPlate and Easy Composites rod and tube data (research sources 24 to 32).
20. Fatigue of FFF PETG, J. Compos. Sci. 5(3):76 (research source 21). https://www.mdpi.com/2504-477X/5/3/76
21. `duet/research/materials_and_joints.md` (this repo, 4 Dec): rules 2 to 4, 13 to 15, 21 to 26, 30, and the sources behind them.
22. Spark, 4 Dec: "all of the damage has come from hard landings"; his crashes: the rods survive, the nodes crack.
