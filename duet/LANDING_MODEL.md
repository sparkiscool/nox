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
- Tried: SUMMARY_COUNT variants on both drones (`duet/results/landing_model_field.md`, every one with its case and joint).
- Pick (DEFAULT): PICK_LINE
- What flips: FLIP_LINE
- Only a coupon settles: the glue strength in a printed socket, the socket bearing and layer factor in a socket, the bumper's
  impact rate, the joints' strength at impact, and (one whole-frame drop) the tilted-landing slap. `duet/coupons/landing_model/`.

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

FIELD_TABLES

## 3. The pick (DEFAULT, 4 Dec)

PICK_SECTION

## 4. What flips in REDO.md

FLIP_SECTION

## 5. What only a coupon settles

| Value | Model's range | Coupon (`duet/coupons/landing_model/README.md`) | Maps to |
|---|---|---|---|
| Glue shear in a printed socket, J-B Weld, 3 mm rod and 6 x 4 tube | 4 to 10 MPa: the biggest lever in the field | pull-out, 3 + 3 + 3 specimens (rod 9 and 13.5 deep, tube 12 deep) | tau = F / (pi d L k), k 0.585; the 9 / 13.5 pair says whether the bond length caps at about 3 d |
| Socket bearing x layer factor, upright and lying | 20 to 50 MPa, 0.45 to 1.0 | side bend, 3 + 3 (rod) + 3 (tube) | sigma_b k = 6 W a / (d L^2) |
| Bumper impact rate | 1.0 to 2.0 | the print_v2 seat drop, then the node drop | r = 1.5 m g (h + x) / E_law(x) |
| Joint strength at impact, and the knock-down | rate 1.0 to 1.4, knock 0.7 to 1.0 | node drop, 3 per drone, staircase, then 10 drops at 70 % | sigma_b k rate = 6 M / (d L^2) at the break, over the side-bend value |
| The slap and the boom whip (dynamic vs quasi-static) | Scout SLAP_RANGE | one whole-frame tilted drop of the built V2 frame with ballast at the electronics' masses, 20 deg, from 5 cm up in 2.5 cm steps until a joint cracks or a rod slips, filmed at 240 fps | the height and joint against the pick's tilt20 case; within 30 % keeps the dynamic model |

Rods surviving for first failure rests on Spark's crashes; the rod margin is reported, not gated, until a whole-frame drop says
otherwise.

## 6. Use

- `python3 duet/tests/landing.py <frame> <assembly> --model v2 [--qs-only] [--out f.json]` and the same flag on
  `duet/tests/landing_s.py`: the pick (QS screen on the v2 capacities, then the dynamic solve on the governing cases). The default
  stays `--model v1` (today's) until Spark switches it.
- `python3 duet/tests/landing_field.py <drone> qs|qscap|qsrest|dyn|bump` reruns the field; `landing_field_report.py` rewrites
  the tables. Times on this box with others running (M): QS stage 8 to 14 min a drone, dynamic stage DYN_TIME.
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
