# Long-travel cars and landing gear: lessons for the sprung cage sections

Spark (5 Dec): "I want to reference the designs of those crazy cars with insane suspension and can survive massive falls and make the design super light weight". On aircraft gear: "I think those are probably some of the most sophisticated dampening deisgn right".

This adds to `springs.md` (which spring) and `suspension_layouts.md` (how to hang the section). It asks what trophy trucks, Ultra4, rally raid, monster trucks, RC bashers, aircraft and helicopter gear do to survive big hits, and what of it works on a sprung rod-and-node cage section with 15 to 20 mm of stroke.

Files:
- `offroad_suspension.json`: one entry per lesson (14) and per test candidate (6), plus the force-curve study.
- `offroad_suspension.png`: five layouts mapped onto a drone corner, and the force-curve chart.
- `offroad_suspension.py`: writes both; the study is in it.

Tags: P published, C calculated, E estimate, M repo, DEFAULT a choice made without Spark. Peak g below excludes 1 g and thrust, and takes CG acceleration only (the tilted landing's rotation is left out).

## In short

1. **Our problem is harsher per mm of travel than a monster truck's.**
   - Drop over travel: ours is 20 at 15 mm and 15 at 20 mm (C). A Monster Jam truck on its 30 ft jumps is at most 12 (C, an upper bound since they land on down ramps, E). A Bell 205A skid at the same 2.43 m/s sink is 1.1 (C).
   - Travel over width: ours is 0.04 to 0.07; Dakar T1+ is 0.15 and the Traxxas UDR is 0.26 (C).
   - So we cannot copy their travel. What we can copy is how they shape the force over the stroke.
2. **Shock absorber efficiency sets the g** (aircraft).
   - eta = energy absorbed / (peak force x stroke). Peak g for a drop h on stroke s: n = h / (eta s) (C).
   - Linear spring 0.5 (C). Oleo struts 0.8 to 0.9 (P [14]). Bell's liquid-spring skid 70 %, 80 % optimal, 90 % achievable (P [18]).
   - 0.5 to 0.8 cuts the peak g by 37 % on the same stroke (C). It is the one lever that costs no space.
3. **Our two landings want two flat steps, 1 : 4** (C). Off-road builders get this from a main spring plus a bump stop; aircraft from a two-stage strut.
   - The 30 deg corner-first landing puts half the energy into one corner; a flat landing gives each corner a quarter.
   - The best per-corner curve is flat to 80 % of the stroke, then flat at 4 x: 25 g at 15 mm, 19 g at 20 mm, ideal.
   - That ideal is a knife edge. Made robust to pads 20 % off (DEFAULT), the TPU version stops at 84 % with 3.9 x: **31 g at 15 mm, 23 g at 20 mm** (C).
   - Against: linear springs 57 / 43 g, one plateau 42 / 32 g, the TPU honeycomb alone 37 / 27 g (C).
4. **The light design is the efficient one** (off-road: the chassis is sized for what the suspension lets through).
   - Every node and rod above the springs is sized for the peak force: Scout 428 N with linear springs, 233 N with the two-step pad at 15 mm; Overseer 1305 N against 711 N (C). That is 46 % less force to build for.
5. **Make the energy leave as heat** (oleo, skid gear). Elastic gear bounces (P [16], [18]). Measure bounce on every candidate.
6. **Two layers, like skid gear** (P [18]) **and FAR 23** (P [14]).
   - A sprung, damped stroke takes every landing.
   - A cheap printed crush fuse behind the stop takes 1.44 x the energy for the hard one: about 1.8 mm of crush at 15 mm of stroke (C).

**Best new pick (DEFAULT): the two-step TPU pad** (candidate 1), with a limit strap (4) and a crush fuse (3).
- It is the honeycomb pad from `springs.md` with a stiffer TPU stop beside it in the same cup. Same TPU mass: 7.5 g Scout, 23 g Overseer for 4 corners (E).
- Honest size of the gain: 16 % over the honeycomb alone at 15 mm (37 to 31 g). The big gain is over linear springs (57 g). Keep the honeycomb alone in the test as the control.
- The zoned friction strut (5) is the high-efficiency, no-bounce option if the TPU pads bounce too much.

## 1. The numbers that matter

### Travel, size, drop and g

| Machine | Travel | Size | Drop or sink | Drop / travel | Peak g | Src |
|---|---|---|---|---|---|---|
| Trophy truck | F 28-30 in, R 34-36 in; 24 / 36 in | 39 in+ tyres, 4130 tube frame | not found | - | not published | P [1][2] |
| Spec Trophy Truck | F 24 in, R 29 in | wheel and tyre over 125 lb | - | - | - | P [3] |
| Dakar T1+ | 350 mm cap | 2.3 m wide, 37 in tyres, 2000 kg | - | - | - | P [10] |
| Monster Jam | up to 30 in, 8 shocks of 50 lb, nitrogen at 250-450 (the page's "pounds") | 10,000 lb min, four-link | 30 ft jumps; record 34 ft | at most 12 (C) | about 15 g at eta 0.8 if it landed flat (C) | P [8][9] |
| Traxxas UDR 1/7 | 3.25 / 3.5 in | 13.4 lb, 13.57 in wide | bad landings did little damage; an arm broke on a steel rod at speed | - | - | P [12] |
| Traxxas X-Maxx | not listed | 8.66 kg, 540 mm wide, 8.4 in tyres, long arms | - | - | - | P [24] |
| Light aircraft (FAR 23) | - | - | 9.2 to 18.7 in limit drop = 2.14 to 3.05 m/s (C); reserve 1.44 x energy | - | - | P [13][14] |
| Bell 205A skid | about 10.6 in | 9,000 lb | 8 ft/s sink = a 0.30 m drop (C) | 1.1 (C) | about 1.6 g at 70 % (C) | P [18] |
| **Scout / Overseer** | **15-20 mm** | **292 / 559 mm wide (M)** | **0.30 m, 2.43 m/s** | **15-20 (C)** | **19-57 g by curve (C)** | |

Our 30 cm drop sits inside the light-aircraft certification band and equals the Bell skid's design sink rate. The difference is the stroke: they get 1.6 to 3 g from 200 to 270 mm; we get 20 to 60 g from 15 to 20 mm.

To reach 20 g at eta 0.8 takes 18.8 mm of stroke (C).

### Our two landings and the force curve

Each corner pad has a force curve over its stroke. The pad is sized so the 30 deg corner-first landing (half the energy into one corner, the DEFAULT bound from `springs.md`) uses the whole stroke. A flat landing then stops wherever the curve has stored a quarter.

| Force curve | eta on the corner hit | Design g, 15 mm | Design g, 20 mm | Flat, pads 20 % weak, 15 mm | Scout / Overseer node load, 15 mm |
|---|---|---|---|---|---|
| Linear spring (coil, carbon leaf, band) | 0.50 | 56.7 | 42.6 | 51.8 | 428 / 1305 N |
| Linear, preloaded to half | 0.75 | 42.3 | 31.7 | 37.3 | - |
| One flat plateau | 0.95 | 42.2 | 31.7 | 35.2 | 318 / 972 N |
| Best dual-rate linear (knee 83 %, x 14) | 0.21 | 48.4 | 36.3 | - | - |
| TPU honeycomb alone (E shape) | 0.35 | 36.6 | 27.4 | 31.1 | - |
| Two flat steps 1 : 4 at 80 %, ideal | 0.40 | 25.1 | 18.8 | **83.6** | 189 / 578 N |
| **TPU two-step, stop at 84 %, x 3.9 (E shape)** | 0.33 | **30.9** | **23.2** | 29.2 | **233 / 711 N** |

All C (`offroad_suspension.py`). The E shapes have a 5 % start ramp and a plateau that rises 15 %.

What it shows:
- **High eta on one hit is not enough.** A single plateau is 95 % efficient on the corner hit, but the flat landing then uses half the stroke at the same force per corner, so it is 42 g.
- **The rule for two steps** (C): with corner share c, put the step at a = 1 / (0.75 + c) of the stroke, with F2 / F1 = (c - 0.25) a / (0.25 (1 - a)). Then n = (0.75 + c) h / s. At c = 0.5: a = 0.8, F2 / F1 = 4.
- **Robustness.** The ideal puts the flat landing exactly on the stop: pads 20 % weak and it hits the stop at 84 g. The robust TPU two-step stays at 28 to 35 g for the stop 5 % early or late, or its stiffness 25 % off (C).
- **The plateau acts as preload.** The Scout's weight is about 2 N a corner against a main plateau near 50 N, so the static sag is a few hundredths of a mm (C). No ride-height problem in the box funnel.
- **Side sections, same rule** (one pad takes half on a glancing hit, all share on a square one, E): 9.6 g at 15 mm, 7.2 g at 20 mm at 1.5 m/s (C).

## 2. Off-road lessons

| Lesson | What they do (P) | For us |
|---|---|---|
| Travel per size | Trophy trucks run 2 to 3 ft of travel, Dakar 350 mm, the UDR 3.5 in on a 13.6 in wide car [1][2][10][12] | Doesn't carry. Their 15 to 26 % of width would add 60 to 120 mm to the Scout cage (C), and the cage-first and box rules pay for it twice. |
| Bypass zones | Top-out zone, ride zone (open tubes), bump zone (all oil through the piston, most damping); not under 5 in of up travel [4] | Carries as zoning: a soft ride zone for weight, prop wash and the funnel; a stiff bump zone; a soft top-out. Made in the pad's curve or a friction rod's grip, not tubes. |
| Bump stops | Hydraulic stop in the last few inches, progressive damping, 4 in travel, 200 psi nitrogen [5]; elastomer stops are progressive [6] | Carries: a stiffer TPU stop in parallel with the main pad, landing at 80 to 85 % of the stroke. TPU stiffens at impact rates (P [22]), which stands in for the hydraulic stop's speed term. |
| Dual rate and preload | Tender then main, the crossover tuned by height, wire, rate and preload; 1 to 2 in of preload; race fronts 12 to 14 in of stroke [7] | Preload raises a linear spring's eta to (1 + p) / 2 (C): use it on coils, carbon and bands, not on TPU (compression set, P [23]). A linear dual rate (48 g) loses to flat steps (31 g) (C). |
| Spring stack | Coils go solid before the shock bottoms and the hit breaks the mount [7] | The rule: the TPU stop ends the stroke, never a coil gone solid, a band at its limit, or a rod on a node. |
| Limit straps | Limit straps on serious off-roaders [1]; Bigfoot #8 (1989): triangulated four-links, bump stops, limit straps, nitrogen shocks [9] | Carries: a TPU strap, or a TPU washer on the captive pin, so the rebound ends softly. |
| Unsprung mass | Wheel and tyre over 125 lb, billet aluminium arms and knuckles [3]; heavier solid axles need more damping [11] | The sprung section is our unsprung mass: its own energy hits with no spring between. 40 g on the Scout (E) is 5.2 % of the energy, 0.12 J (C). Keep the section at most 5 % of the drone (DEFAULT) and put a thin TPU foot at its contacts. |
| Chassis after suspension | 4130 tube frames [2]; 2 in DOM cell, 1.75 in fore and aft, 1/8 in wall [3] | Size the core, attach nodes and rigid cage for the peak force the pads let through (233 N Scout, 711 N Overseer at 15 mm; 175 / 534 N at 20 mm, C), with the stop engaged before anything rigid touches. |
| Long arms, four-links | A-arms, four-links, radius arms [1]; long arms keep the wheel from tucking [3]; four-links on monster trucks [9] | Mostly doesn't: they locate a tyre and carry drive and braking. The part that carries over is the motion ratio (a pad mid-arm sees half the contact's stroke) and an arc that follows forward drift (panel 5). |

## 3. Aircraft and helicopter gear

| Lesson | What they do (P) | For us |
|---|---|---|
| Efficiency | Oleo 0.8 easily, over 0.85 to 0.9 with stroke-variable damping; light aircraft 0.8 to 0.9, not below 0.75; solid springs less efficient [14][17] | The target for our pads: eta near 0.8 on each step (graded cells or friction). |
| Metering pin | The pin sets the orifice area along the stroke so the load stays nearly constant, for the least load and gear weight; small orifice first, then large, then closing [15]; set by position, so tuned for one landing case [14] | Carries as geometry: grade the TPU cell walls along the pad height (graded honeycombs, P [22]), or zone the grip of a friction collet along a rod. A known 30 cm case is what a metering pin is good at. |
| Oleo strut | Gas spring carries the weight and stiffens; oil through the orifice turns the hit to heat and damps rebound; a coil spring gives it back as a bounce [16]; two-stage struts run the low-pressure chamber alone for 50 to 65 % of the stroke [14] | The principle carries: pair an element that pushes hardest early (friction, rate-stiffened TPU) with one that rises late (densifying cells, spring) for a flat sum. The hardware doesn't: the smallest RC oil shocks are 6 g each and single-axis (P [25]). |
| Spring-steel legs | One-piece leg, low drag, maintenance-free; 37 to 40 lb a pair; too soft risks a prop strike [19] | Our carbon rods are this: light, no damping, they bounce. Too soft breaks the cage-first rule the same way. |
| Rubber donuts | Mooney stacks harden with age, then the hit goes into the wing; heavy models fail in 1 to 2 years, light ones last about 10 [21] | TPU is our rubber donut: print the date on each pad and replace on a schedule (DEFAULT), and test after heat. |
| Bungee | Hundreds of pounds of force for ounces; replaced every 500 h or 3 years by AD; overstress breaks strands [20] | Bands are the lightest spring (`springs.md`); give them a replacement interval and a stop. |
| Solid vs fluid | Solid springs are simpler, more reliable and cheaper; their weight penalty is negligible on small aircraft; the Twin Otter uses rubber [17] | At our size the solid (printed) spring wins; get efficiency from its shape, not from fluid. |
| Skid gear | Elastic cross tubes bounce; a liquid spring was added for rebound damping; past its 10.6 in the tube yields at a near-constant load for a crash [18] | Two layers: a damped stroke for every landing, a cheap crush fuse for the one past it. Carbon breaks rather than yields, so the fuse is a printed PETG insert. |
| Drop test | Limit drop h = 3.6 (W/S)^0.5 in, 9.2 to 18.7 in; tyre deflection counts as stroke; wing lift up to 2/3 of weight [13]; reserve 1.44 x limit energy [14] | Adopt the reserve case: 1.44 x E with the core untouched (DEFAULT). Count the TPU foot's squash as stroke. Our thrust over 20 mm of stroke is a small term (C). |

## 4. Candidates added to the test

| # | Candidate | From | Build | g at 15 / 20 mm (C) | Mass (E) | Test |
|---|---|---|---|---|---|---|
| 1 | **Two-step TPU pad** | Main spring + bump stop; two-stage oleo | Honeycomb main pad and a stiffer TPU stop in one cup; the stop touches at 84 % with 3.9 x the force. One print with two cell densities, or two parts. | 30.9 / 23.2 (ideal 25.1 / 18.8) | Same as one pad: 7.5 g Scout, 23 g Overseer for 4 | Drops at 30 cm flat and 30 deg corner: peak g, stroke used, bounce; force-stroke slow and at drop speed; 100 landings |
| 2 | Graded cells, the printed metering pin | Metering pin | Grade wall thickness along the height so each step stays flat | toward 25 / 19 | as 1 | Print 3 gradings, keep the flattest |
| 3 | Crush fuse | Bell yielding cross tube; FAR 23 reserve | Single-use PETG honeycomb insert under the stop's seat, crushing at 1.2 x the stop force; takes 0.50 J Scout, 1.52 J Overseer in 1.8 mm (2.4 mm at 20 mm of stroke) | caps the reserve case at 1.2 x | under 1 g a corner | Crush force spread over 10 prints; the node survives 1.2 x |
| 4 | Limit strap, soft top-out | Limit straps; top-out zone | TPU strap or TPU washer on the captive pin | - | under 1 g a corner | Slow-motion top-out |
| 5 | Zoned friction strut | Metering pin; bypass zones | Ball-ended strut beside the pads: 3 mm rod in a split PETG or TPU collet, light grip in the ride zone, tight in the bump zone; a TPU strap returns it; pads locate the section | toward 25 / 19, almost no bounce (E) | 2 to 3 g a corner | Friction repeat over 100 strokes, wear, full return, a 30 deg hit |
| 6 | Preloaded band or coil | Bungee gear; 1 to 2 in preload | Band or stock coil held at half its peak by the captive pin; not TPU pads | 42.3 / 31.7 | bands lightest | Preload loss after 100 landings and a week of sun; bounce |

Test plan, in order (DEFAULT):
1. The honeycomb pad alone (the control from `springs.md`) and candidate 1 on the same rig, at 15 and 20 mm.
2. Candidate 2 if candidate 1's steps are not flat.
3. Candidate 3 on the winner, dropped from 0.43 m (1.44 x E).
4. Candidate 5 only if bounce is too high: a TPU pad that returns half its energy bounces about 15 cm from 30 cm (E).
- Every test records: peak g at the core, stroke used, bounce height, and whether anything rigid touched.

## 5. On the two sections

**Bottom section (landings, 20 mm of stroke, as in `suspension_layouts.md`):**
- A two-step TPU pad at each attach node (4 on the Scout), captive pin through it with a TPU washer as the top-out strap.
- A crush fuse in each node's pad seat.
- A thin TPU foot at each contact node, counted as stroke.
- The section itself at most 5 % of the drone's mass.
- Core attach nodes and rigid cage sized for 175 N (Scout) and 534 N (Overseer) at 20 mm, from the pads' peak (C).
- 23 g at 20 mm for both landings (C), under the about 50 g electronics limit (E, `springs.md`).

**Side sections (1.5 m/s):**
- The same pad at 3 to 4 nodes of each section: 7.2 g at 20 mm (C).
- Strap and fuse as for the bottom.
- No friction strut: glancing hits load it off its axis.
- Side travel still adds to the cage width; the corner chamfer rule in `suspension_layouts.md` stands.

TPU rule: the repo allows TPU only for feet, skids and strips. A pad is a foot by function, but read strictly it needs Spark's call (as in `suspension_layouts.md`).

## 6. What does not carry over

- **Travel.** Their 15 to 26 % of width is out of reach at our size.
- **Oil and gas.** Bypass tubes, nitrogen bump stops and oleo struts need seals and machining. RC oil shocks exist at 6 g but are single-axis.
- **Linkages built round a tyre.** Wishbones, four-links and trailing arms locate a wheel and carry drive and braking.
- **Plastic yield of the main structure.** Carbon breaks instead of yielding, so only a printed fuse yields.
- **Wing lift.** Aircraft count lift during the drop; our thrust over a 20 mm stroke is small (C).

## Sources

1. "Suspension savvy" (trophy truck travel, link types, limit straps), Off-Road.com. https://off-road.com/trucks-4x4/suspension-savvy-18800.html
2. Trophy truck (Wikipedia). https://en.wikipedia.org/wiki/Trophy_truck
3. Spec Trophy Truck (travel, tubing, wheel mass, billet arms), Hagerty. https://www.hagerty.com/media/?p=197684
4. "Learn more about bypass shocks", AccuTune Offroad, 9 Mar 2021. https://accutuneoffroad.com/byass-shocks-part-i/
5. Radflo 2.5 in hydraulic bump stop, 4 in travel (listing). https://www.vividracing.com/off-road-inch-hydraulic-bump-stop-inch-shaft-inch-travel-radflo-suspension-p-152492155.html
6. Bump stop mechanism (progressive elastomer stop model), FIRGELLI. https://www.firgelliauto.com/blogs/mechanisms/bump-stop
7. "Off-road springs and shocks: smart setups" (ADS, dual rate, preload, spring stack), Holley, 12 Jul 2024. https://www.holley.com/blog/post/off-road_springs_and_shocks_smart_setups_for_great_performance/
8. Monster Jam, "Monster shocks". https://www.monsterjam.com/wp-content/uploads/2023/12/Monster-Jam-Monster-Shocks-ENGLISH.pdf
9. Monster truck (Wikipedia). https://en.wikipedia.org/wiki/Monster_truck
10. "The technical and regulatory battle of the Dakar 2022" (T1+ rules), Motorsport.com, 4 Jan 2022. https://www.motorsport.com/dakar/news/the-technical-and-regulatory-battle-of-the-dakar-2022/7057880/
11. Moghaddam, "No limits: the differences in 4400 class suspension", Driving Line, 3 Feb 2019. https://drivingline.com/articles/no-limits-the-differences-in-4400-class-suspension
12. Traxxas Unlimited Desert Racer review, BigSquidRC, 13 Apr 2018. https://www.bigsquidrc.com/traxxas-unlimited-desert-racer-review/
13. 14 CFR 23.725, limit drop tests (2010 edition). https://www.govinfo.gov/content/pkg/CFR-2010-title14-vol1/pdf/CFR-2010-title14-vol1-sec23-725.pdf
14. Wolejsza, Kowalski, Lafitte, Mikulowski, Remmers, "State of the art in landing gear shock absorbers", Transactions of the Institute of Aviation 181, 2005. https://yadda.icm.edu.pl/baztech/element/bwmeta1.element.baztech-article-BSW4-0021-0014/c/Wolejsza_state_PIL_181_2005.pdf
15. US 2,655,232, "Metering pin for aircraft landing gear", McDonnell, 1953. https://patents.google.com/patent/US2655232A/en
16. Oleo strut (Wikipedia). https://en.wikipedia.org/wiki/Oleo_strut
17. Aircraft Landing Gear Design: Principles and Practices, ch. 5 "Shock absorber design" (excerpt). https://www.globalspec.com/reference/21949/203279/chapter-5-shock-absorber-design
18. US 3,716,208, "Energy absorbing landing gear", Textron (Bell), 1973. https://patents.google.com/patent/US3716208
19. Bingelis, "Spring steel landing gears", EAA Sport Aviation, May 1979. https://www.eaa.org/eaa/aircraft-building/BuilderResources/while-youre-building/building-articles/landing-gear-wheels-and-brakes/spring-steel-landing-gears
20. "Airframe and powerplant: shock absorbers" (bungee rings), AOPA, 1 Feb 2007. https://www.aopa.org/news-and-media/all-news/2007/february/01/airframe-and-powerplant-(2)
21. King, "Where the rubber meets the load" (Mooney rubber donuts), Plane & Pilot, 27 Apr 2020. https://planeandpilotmag.com/where-the-rubber-meets-the-load/
22. Bates, Farrow, Trask, graded TPU honeycombs in compression and impact, Materials and Design 2019. https://research-information.bris.ac.uk/ws/files/183973872/1_s2.0_S0264127518308256_main.pdf
23. Covestro, mechanical properties of TPU (compression set). https://solutions.covestro.com/it/highlights/articles/theme/product-technology/mechanical-properties-tpu
24. Traxxas X-Maxx 8S belted (77096-4) specifications. https://traxxas.com/x-maxx-77096-4
25. INJORA 53 mm 6 g shocks for 1/18 crawlers. https://toytooth.com/products/injora-53mm-6g-each-shocks-absorber-oil-threaded-damper-for-trx4m-trx4mt-1-18-rc-crawler-upgradered

Repo (M): masses and landing energies from `springs_calc.py` and `springs_candidates.json`; cage widths from the duet frame models (`scout.frame.json`, `overseer.frame.json`); corner share, electronics limit, TPU rule and chamfer from `springs.md` and `suspension_layouts.md`.

Searched but not used:
- Ultra4 travel numbers (not given in the pages read);
- the Losi DBXL specs (page had none);
- a NASA landing-gear report (fetch failed);
- published design g for desert trucks (none found).
