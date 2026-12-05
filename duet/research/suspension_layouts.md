# Suspension layouts for the floating cage sections

How to hang a floating cage section on its springs. The floating part is the cage itself: a section of 3 mm and 6 mm carbon rods on printed nodes, not a plate. The top, the prop ring and the core stay rigid. Spark's concept (5 Dec) has two separately sprung parts.

**Bottom section, for landings.**
- Case: 30 cm drop at 2.43 m/s, straight down, or tilted up to 30 deg so it lands corner-first, with a little sideways drift.
- Energy to absorb (C, `springs_candidates.json`):
  - total: Scout 2.27 J, Overseer 6.93 J;
  - first corner on a tilted landing: Scout 1.13 J, Overseer 3.45 J.

**Side sections, for sideways hits.**
- Case: each side section on its own springs, hit sideways at up to 1.5 m/s.
- Energy to absorb: Scout 0.87 J, Overseer 2.64 J (C).

Files:
- `suspension_layouts.json`: one entry per layout, with strokes, joints, mass, failure modes, uses, our-scale needs, scores and sources.
- `suspension_layouts.png`: a side view of each layout, plus the corner seam.
- `suspension_layouts.py`: writes both.
- `springs.md`: the spring choice. This file covers the arrangement.
- Tags: P published, C calculated, E estimate, M repo.

## Ranking

Each layout was scored 1 to 5 on six criteria. The scores are E; the weights are DEFAULT.

| Criterion | Weight |
|---|---|
| Mass | 3 |
| Motion | 3 |
| Damping | 2 |
| Simplicity | 2 |
| Buildable at our scale | 2 |
| Centring | 1 |

What each criterion means is in the JSON's `criteria`.

**Bottom section (landings):**

| # | Layout | Score | Why, for us |
|---|---|---|---|
| 1 | Elastomer pads at the attach nodes | 59 | Works in every axis. Progressive. Damps itself. No moving joints. 14 g Scout, 35 g Overseer with cups (E). |
| 2 | Flexure legs: carbon rods or leaves in bending | 50 | No moving joints. Spring and guide in one, from parts on hand. Bounces unless a TPU stop is added. |
| 3 | Cross-tube skid: bowed cross rods | 49 | Same physics as 2 under the bottom only. Roll-compliant for one-side landings. Elastic skids are bouncy (P [9]). |
| 4 | Prestressed tension bands | 48 | Lightest (latex). Takes every axis. Needs at least 7 bands and preload. Latex ages. |
| 5 | Telescopic leg / sliding pillar | 43 | Simple and damps by friction or oil (6 g RC oil shocks, P [25]). A 30 deg load has a side share of half the axial load, which binds a short bushing. |
| 6 | Wire rope isolators | 41 | Best damping (zeta 0.21 to 0.43 loaded, P [17]), but the smallest part found weighs 370 g (P [19]). |
| 7 | Trailing link | 40 | One pin a corner. Drift along the arm becomes stroke. Lateral drift loads the pin. |
| 8 | Euler-rod tripods | 38 | Flat force (lowest peak g) and no sag. Needs 287 mm pinned rods for 15 mm (C). |
| 9 | Four-bar / parallelogram | 36 | Keeps the section level, but strokes in one arc only. Drift goes straight through. |
| 10 | Hexapod | 36 | Every stiffness can be set, but it needs 12 ball joints (P [16]). |
| 11 | Angled coilovers with ball ends | 35 | 4 ball-ended struts leave 2 free modes (C), so a guide is needed. |
| 12 | Rocker / pushrod, inboard coil | 32 | Needs its own locating arms. |
| 13 | MacPherson strut | 30 | Binds like the telescopic leg, and adds an arm. |
| 14 | Double wishbone | 25 | Built to keep a tyre upright. 6 joints a corner. |
| 15 | Multi-link | 23 | Same purpose as the wishbone, with 10 joints. |

**Side section (1.5 m/s):**

| # | Layout | Score | Why, for us |
|---|---|---|---|
| 1 | Elastomer pads at 3 to 4 nodes | 60 | Off-centre and glancing hits stroke the near pads. Spread pads resist tipping. 1.4 g of TPU (Scout), 4.4 g (Overseer) (C). |
| 2 | Flexure legs | 50 | Jointless, on hand, no damping. |
| 3 | Tension bands | 48 | As for the bottom. |
| 4 | Telescopic | 43 | Fine for square hits. Glancing hits bind. |
| 5 | Four-bar / two-rod parallel flexure | 42 | Keeps the section parallel, so an off-centre hit cannot tip it into a prop. |
| 6 | Wire rope | 41 | As for the bottom. |
| 7 | Euler-rod tripods | 38 | As for the bottom. |
| 8 | Trailing link | 37 | As for the bottom. |
| 9 | Hexapod | 36 | As for the bottom. |
| 10 | Angled coilovers | 35 | As for the bottom. |
| 11 | Rocker / pushrod | 32 | As for the bottom. |
| 12 | MacPherson | 30 | As for the bottom. |
| 13 | Double wishbone | 25 | As for the bottom. |
| 14 | Multi-link | 23 | As for the bottom. |

**Pick (DEFAULT, E): elastomer pads for both.**

Bottom section:
- A TPU 95A honeycomb pad at each attach node of the bottom ring, 4 on the Scout.
- Pad size: about 30 mm tall for 15 mm of travel, 8.5 mm square on the Scout and 15 mm on the Overseer (C).
- Each pad sits in a PETG cup on the core's node, with a captive pin through it as the travel stop.

Side sections: the same pads at 3 to 4 nodes of each side section.

Fallback if TPU is ruled out: carbon flexure legs with a small TPU stop, for the bottom and for the side sections. A two-rod parallel flexure for a side section that must stay parallel.

TPU rule: the repo rule allows TPU only for feet, skids and strips. A TPU suspension pad is a foot by function, but read strictly it needs Spark's call.

## What drives the ranking

1. **Tilted landings load the bottom in shear as well.**
   - At 30 deg, half the hit is sideways to the normal (C).
   - The drift adds friction up to 0.6 x the normal force (LANDING_MODEL DEFAULT friction, M).
   - Layouts that stroke in every axis (pads, bands, flexures, hexapod, wire rope) take it.
   - Slides and single-axis struts bind, or take it rigidly through their arms.
   - Aircraft oleo studies model only the vertical stroke and leave tilt and drift out (P [11]).
2. **Count the constraints (C).**
   - n struts with ball ends give at most n stiff directions. Six (the hexapod) is the least that holds a section in every direction without a guide.
   - Tension bands need n + 1 = 7.
   - In a hexapod with strut angle a from the normal: k_z = 6 k cos²a and k_x = k_y = 3 k sin²a. Shear at 1/5 to 1/2 of normal (Flyability's 2 to 5 x compliance, P [1]) needs a = 32 to 45 deg.
3. **A corner hit and a flat landing want different springs (C, `springs.md` 1.4).**
   - Four linear corners, each sized for the 30 deg first hit, make the flat landing √2 harder: 57 g at 15 mm of travel, 42 g at 20 mm, against an electronics limit of about 50 g.
   - A progressive pad (TPU honeycomb) or a plateau spring (Euler rod) keeps the flat landing at v²/x: 40 g at 15 mm, 30 g at 20 mm.
   - So: 20 mm of travel, progressive.
4. **Car layouts solve problems we do not have.**
   - Wishbones, multi-link and MacPherson exist to hold a tyre's camber and carry traction (P [14]).
   - A cage section has no tyre.
   - They cost 6 to 10 joints a corner.
5. **Side sections are hit off-centre and at a glance.**
   - Pads spread over 3 to 4 nodes resist tipping. A parallelogram keeps the section parallel.
   - Side travel adds to the cage offset. The cage-first rule (cage at least 3 mm ahead of props) holds at full stroke, so props sit at least stroke + 3 mm behind a side section at rest.
   - 15 mm of side travel makes the drone about 30 mm wider (C).
6. **The box funnel catches the cage bottom (M, `CLAUDE.md`).**
   - A sprung bottom sags sideways under the funnel's centring force.
   - Check that sag in the system model. A hard stop, or shear stiffness, keeps it small (E).
7. **Damping.**
   - Only elastomers, wire rope, oil and friction damp.
   - Carbon and steel springs bounce: Bell's elastic skids were "bouncy" (P [9]).
   - Flyability's cage patent asks for zeta 0.4 to 0.6 (P [1]).

## How caged drones and landing gear take hits

| Build | What it does | Src |
|---|---|---|
| Flyability Elios 2 and 3 | Fixed carbon cage with a soft coating, modular subcomponents and thermoplastic-elastomer suspensions. Elios 3: at least 100 hits under 2 m/s frontal with no damage. | P [2] |
| Flyability cage patent | Suspension compliance in shear 2 to 5 x that in compression; zeta 0.4 to 0.6; 1 to 10 J on 100 to 500 mm cages; K = 50 N/mm on a 200 mm radius cage. | P [1] |
| Gimball / Elios 1 (Briod et al. 2014) | The cage turns on a 3-axis gimbal instead of springing: 84 g cage and 56 g gimbal on a 385 g robot. Survived 3 m/s; printed joints and gimbal joints broke first. Flyability later moved to fixed cages with elastomer suspensions. | P [3], [2] |
| Klaptocz et al. 2013 | 24 pinned 2 mm carbon rods in 8 tetrahedra buckle as Euler springs: 40 g on 282 g, 1.5 J a rod. Rods hit off their axis bend and stop being springs. | P [4] |
| Zha et al. 2022 tensegrity | 6 carbon struts held by nylon strings. 50 g shell on a 250 g quad in simulation; peak stress 34 MPa vs 100 MPa for a prop guard. | P [5] |
| CogniFly 2022 | Carbon rods in TPU 95A joints. Drops to 7 m/s with no damage. | P [6] |
| Liu and Karydis 2020 | One prismatic joint per arm with a 1/18 RC car shock. 1.42 kg; recovered after wall hits up to 2.58 m/s. | P [7] |
| Drone landing gear sold | Rubber grommets and end caps, no real travel: Tarot TL8X027, 175 g; HobbyKing crab legs, 220 g. | P [20][21] |
| Ni et al. 2022 | Adaptive four-leg gear with a slanted spring-damper at each passive ankle. 1.5 m/s drops on a 10 deg slope. | P [8] |
| Bell skids | Elastic cross tubes are bouncy, so a liquid spring was added, then plastic tube yield for crashes (1973). Later cross tubes are shaped against cracking at the saddles (2020). | P [9][10] |
| Spring-steel legs (Bingelis 1979) | The leg is the spring. One bolt makes a long lever into the mount, which needs a cradle. Shot peen it. Too soft risks prop strikes. | P [12] |
| Trailing-link gear | Smoother landings than a straight strut; more parts and weight. | P [13] |
| Sliding pillar | Morgan has used it since 1909. Almost no camber change, but the track width varies. | P [15] |

## Where two sprung sections meet

What real designs do:
- **Car bumper corners.** The beam ends are mitred, and a separate crushable corner piece nests into the beam's open end (Shape Corp, US 7,147,258, 2006) or snaps into it (SABIC, US 8,505,990, 2013). One part owns the corner, and the corner piece crushes on corner hits.
  - The corner piece exists because a welded, mitred beam corner is costly and inconsistent (P [22]).
  - FMVSS corner tests need the system to reach past the side rails (P [23]).
- **Robot vacuum bumper** (iRobot, US 11,213,181, 2022). One floating bumper wraps the front and both corners on four spring modules, so there is no seam at a corner. Hall sensors read which way it moved (P [24]).
- **Flyability modular cage.** The modules snap together at corner connectors made to unplug at 70 to 90 % of the beam's rupture strain. The seam is at a node, and it is the fuse (P [1]).
- **Gimball.** One rotating shell, so there are no seams (P [3]).

For us (DEFAULT, C for the sizes; drawn in the PNG's last panel):
1. **One section owns each corner, split by a chamfer.**
   - The bottom ring's edge sits a = side stroke + 3 mm inside the side face.
   - The side section's lower edge sits b = (3 + a sin 30 + bottom stroke x cos 30) / cos 30 above the bottom plane.
   - Then a 30 deg landing never reaches the side, even at full bottom stroke, and a wall never reaches the bottom at full side stroke.
   - At 15 mm strokes: a = 18 mm and b = 29 mm. The bottom owns contact normals from 0 to about 58 deg off vertical, and the side owns the rest.
   - At 20 mm strokes: a = 23 mm and b = 37 mm.
2. **Strokes slide past each other.**
   - With that chamfer, the bottom's upward stroke and the side's inward stroke move the two edges past each other. At both full strokes at once they are still 3 mm apart (C).
   - Side-to-side vertical corners close only when a corner hit pushes both sections in at once. Treat them the same way in plan: one section owns the corner, behind a chamfer.
3. **No rigid rod crosses a seam.** A rod across a seam ties the two springs together. Where one must cross, give it an all-axis pad at one end.
4. **Seam connectors are fuses.** Following Flyability, a seam connector lets go before a rod breaks. That fits the repo rule that a cheap node fails first.

## Sources

1. US 11,661,188, "Unmanned aerial vehicle and protective outer cage therefor" (Flyability listing; read for `cage_and_crash.md`). https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11661188
2. Flyability Elios 3 technical specifications, 2022. https://nexxis.com/wp-content/uploads/sites/3/2022/06/20220519_E3_Tech_Spec_web_version.pdf
3. Briod, Kornatowski, Zufferey, Floreano, "A collision resilient flying robot", J. Field Robotics 2014. https://infoscience.epfl.ch/record/190790/files/collision_resilient_flying_robots_LIS2014.pdf
4. Klaptocz et al., "Euler spring collision protection for flying robots", IROS 2013. https://infoscience.epfl.ch/record/187769/files/cage-IROS.pdf?version=1
5. Zha, Wu, Dimick, Mueller, "Design and control of a collision-resilient aerial vehicle with an icosahedron tensegrity structure", 2022. https://ar5iv.labs.arxiv.org/html/2211.12045
6. de Azambuja et al., CogniFly, 2022. https://ar5iv.arxiv.org/html/2107.11090
7. Liu and Karydis, "Toward impact-resilient quadrotor design...", 2020. https://ar5iv.labs.arxiv.org/html/2011.02061
8. Ni, Yin, Wei, Zhong, Nie, "Landing stability of four-legged adaptive landing gear for multirotor UAVs", Aerospace 2022. https://www.mdpi.com/2226-4310/9/12/776/html
9. US 3,716,208, "Energy absorbing landing gear", Textron, 1973. https://patents.google.com/patent/US3716208
10. US 10,858,091, "Helicopter skid landing gear", Bell, 2020. https://patents.google.com/patent/US10858091
11. Dinc et al., "Dynamics of oleo-pneumatic landing gear systems for carrier-based UAVs", Aerospace 2025. https://mdpi.com/2226-4310/12/2/127
12. Bingelis, "Spring steel landing gears", EAA Sport Aviation, May 1979. https://www.eaa.org/eaa/aircraft-building/BuilderResources/while-youre-building/building-articles/landing-gear-wheels-and-brakes/spring-steel-landing-gears
13. Mark, "How it works: trailing-link landing gear", Flying, 2017. https://www.flyingmag.com/how-it-works-trailing-link-landing-gear/
14. Double wishbone suspension (Wikipedia). https://en.wikipedia.org/wiki/Double_wishbone_suspension
15. Sliding pillar suspension (Wikipedia). https://en.wikipedia.org/wiki/Sliding_pillar
16. Jahn, CSA Engineering, multi-axis hexapod for vibration isolation, ASME 2007 (Moog white paper). https://moog.com/content/dam/moog/literature/sdg/space/white-papers/vibration-isolation-white-paper.pdf
17. Tapia-González and Ledezma-Ramírez, wire rope isolator damping, 2017. https://core.ac.uk/download/288471321.pdf
18. Leblouba, Balaji, Muhammad, wire rope isolators in tension, compression, shear and roll, Heliyon 2022. https://pmc.ncbi.nlm.nih.gov/articles/PMC9557911
19. RS PRO wire rope isolator datasheet (smallest 370 g, 200 to 300 N). https://docs.rs-online.com/1c7f/A700000014727688.pdf
20. Tarot TL8X027 landing gear. https://zbotic.in/product/tarot-landing-gear-carbon-fiber-shock-landing-gear-metal-reinforced-25-to-16mm-tl8x027/
21. HobbyKing crab-leg landing gear. https://hobbyking.com/en_us/shock-resistant-crab-leg-deluxe-landing-gear-set-black.html
22. US 7,147,258, "Bumper with nesting energy-absorbing end piece", Shape Corp, 2006. https://patents.google.com/patent/US7147258
23. US 8,505,990, "Corner energy absorber and bumper system", SABIC, 2013. https://patents.google.com/patent/US8505990
24. US 11,213,181, "Floating bumper in autonomous cleaning robot", iRobot, 2022. https://patents.google.com/patent/US11213181
25. INJORA 6 g 1/18 shocks (oil, 13.5 mm travel). https://toytooth.com/products/injora-53mm-6g-each-shocks-absorber-oil-threaded-damper-for-trx4m-trx4mt-1-18-rc-crawler-upgradered

Repo (M):
- `duet/research/cage_and_crash.md`: rules 13, 14, 16; sections 1.1, 1.8, 1.11.
- `duet/research/materials_and_joints.md`: rule 34 (TPU shear and compression pads).
- `duet/LANDING_MODEL.md`: friction 0.6.
- `springs.md`.

Searched but not opened in full:
- motorsport side-impact and modular crash structure patents (results only, not used);
- the ACE and Enidine compact wire-rope catalogs (redirect, site error).
