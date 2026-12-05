# Springs for the sprung cage sections ("bouncy armor")

Research for Spark's 5 Dec ask: "do a research into the best coil design for lightweight applications". In his concept, the core and the prop cage stay rigid. The bottom of the cage, and separate side sections, float on light springs.

- Target (DEFAULT): no damage from a 30 cm drop (2.43 m/s, C) at any tilt up to 30 deg, and a sideways hit at the 1.5 m/s speed cap.
- This file supplies the candidate springs only. The landing field (another worker) decides the stiffness and travel.
- How the springs are arranged is in `suspension_layouts.md`.
- Numbers come from `springs_calc.py`, which writes `springs_candidates.json` and `springs_energy.png`.
- Tags: P published, M mesh or repo file, C calculated here, E estimate, F frame model.

## 0. The answer

Energy each spring stores per gram, at 1e5 landings (E from P):

| Spring | J/g |
|---|---|
| Latex band | 1.0 |
| TPU 95A | 0.60 to 0.66 |
| Tapered carbon leaf | 0.48 |
| 3 mm carbon rod as an Euler spring | 0.30 |
| Titanium beta-C coil | 0.23 |
| 3 mm rod in bending | 0.20 |
| Steel coils | 0.11 to 0.15 |
| Printed PETG / PCTG | 0.01 to 0.03 |

Per gram, a coil is not the lightest spring. Elastomers and carbon leaves store 2 to 4 times more.

Mass for the 30 cm target (C):

| Spring | Bottom, 4 corners, each sized for the 30 deg corner hit | One side section, 1.5 m/s hit |
|---|---|---|
| TPU 95A honeycomb | Scout 7.5 g, Overseer 23 g | Scout 1.4 g, Overseer 4.4 g |
| Music wire coils | Scout 32 g, Overseer 98 g | Scout 6.1 g, Overseer 18.7 g |

The coils also need guide pins and a damper.

**Best single pick: a printed TPU 95A honeycomb pad at each attach node.**
- It is the lightest printable spring (0.60 J/g at 1e5, E; 0.91 J/g measured one-off, P [16]).
- It works in every axis.
- It damps itself (zeta about 0.1 to 0.2, E).
- It hardens at the end of its stroke. That progressive curve is what lets one set of corner springs take both a flat landing and a 30 deg corner hit (section 1.4).
- It is the material the repo already prints for feet.

Catch: the repo rule says "TPU only for feet, skids and strips". A TPU suspension pad is a foot by function, but read strictly the rule needs Spark's call.

**Best coil, if it must be a coil:**
- Material: music wire (ASTM A228) at small wire diameter, because strength rises as d falls.
- Shape: index C 6 to 7, 10 to 20 active coils, four small springs in parallel rather than one big one.
- Finish: preset and shot peened (+20 to 30 % stress, P [8]).
- On a guide pin, with a TPU bump stop for damping.
- Titanium beta-C cuts the coil mass by 30 to 40 % (C) but is custom only.

## 1. Method

### 1.1 Energy to absorb

- Drop: v = sqrt(2 g 0.30) = 2.43 m/s (C). Masses: Scout 768.6 g, Overseer 2346.9 g (M, `duet/results/*_duet*.json` T4).
- Total landing energy E = 0.5 m v²: Scout 2.269 J, Overseer 6.929 J (C).
- A spring that strokes x also takes m g x: +5 % at 15 mm (C), inside the margins below.
- Side hit at the 1.5 m/s cap: 0.5 m v² = Scout 0.865 J, Overseer 2.640 J (C). A hit through the CG puts all of it into one side section, so each side section is sized for all of it (C).

### 1.2 Share of the energy on a tilted, corner-first landing

A one-point hit only engages an effective mass (Stronge's impact mechanics, P):

m_eff = 1 / (1/m + (r×n)ᵀ I⁻¹ (r×n))

I evaluated this on both V2 frame models, every 15 deg of heading, at tilts of 0, 10, 20 and 30 deg (F, `nox` frame jsons via a helper):

| Drone | Median m_eff / m at 30 deg | Max m_eff / m at 30 deg |
|---|---|---|
| Scout | 0.24 | 0.46 |
| Overseer | 0.24 | 0.37 |

On a flat landing about 8 nodes touch, each at m_eff / m 0.15 to 0.16.

Design share per corner section: 0.5 E (E). This covers the worst first hit and the slap's second hit.

Energy per section:

| Case | Scout | Overseer |
|---|---|---|
| Flat, shared by 8 | 0.283 J | 0.863 J |
| Flat, shared by 3 | 0.754 J | 2.302 J |
| Tilt, first hit | 1.131 J | 3.453 J |
| Side hit, 1.5 m/s | 0.865 J | 2.640 J |

All C.

### 1.3 Energy per gram of spring (C, from P material data)

Helical coil (torsion):

u = τ² / (4 G ρ) × η, with η = 1/Kw² × Na/Nt

- Wahl factor Kw = (4C-1)/(4C-4) + 0.615/C.
- At C 8 and Na 8 of Nt 10, η = 0.57.

Bending spring:

u = E ε² / (k ρ), or σ² / (k E ρ)

| Shape | k |
|---|---|
| Round cantilever or bow | 24 |
| Pinned rod after buckling (sine bow) | 16 |
| Rectangular leaf | 18 |
| Constant-stress tapered leaf | 6 (9 used, for clamp losses) |
| Wave spring | 18 |
| Belleville disc | 12 |

Elastomer (secant): u = 0.5 σ ε / ρ.

Allowable stress or strain:
- One-off ("static"): the static allowable.
- 1e5 cycles ("fatigue"): the fatigue value. The fatigue value is capped at the static one.

Steel wire strength falls with diameter (P [1]):
- music wire Sut = 2211 / d^0.145 MPa;
- Cr-Si 1974 / d^0.108;
- 302 stainless 1867 / d^0.146.

Static allowable shear, as a share of Sut (P [1]):
- 45 % music wire;
- 50 % hardened and tempered;
- 35 % austenitic stainless;
- 60 to 70 % after set removal.

Fatigue at 1e5 cycles: 36 % unpeened and 42 % peened. These are P from the Shigley / Associated Spring cyclic table. They were not re-read online, because the copies found had the table as an image [2][7].

### 1.4 Sizing rules

Linear spring (C):
- k = 2 E / x²
- peak force F = 2 E / x
- spring mass = E / u
- peak deceleration of a single spring taking all of E: a = v² / x

At 2.43 m/s that peak deceleration is 40 g at 15 mm and 30 g at 20 mm (C), against an electronics limit of about 50 g (P, FlexiQuad via cage research rule 14).

Sizing for the corner hit stiffens the flat landing (C). Four linear corners, each sized to store 0.5 E in x, make the flat landing √2 harder: 57 g at 15 mm, 42 g at 20 mm. Two kinds of spring avoid this:
- a plateau spring (Euler rod), which gives v²/x;
- a progressive spring (TPU honeycomb, soft then hard).

So the travel should be 20 mm, and the spring progressive or plateau (E).

Side section (C):

| Travel | Scout rate | Scout peak force | Overseer rate | Overseer peak force | Peak deceleration |
|---|---|---|---|---|---|
| 15 mm | 7.7 N/mm | 115 N | 23.5 N/mm | 352 N | 15 g |
| 20 mm | 4.3 N/mm | 86 N | 13.2 N/mm | 264 N | 11.5 g |

## 2. Ranked comparison (all 21)

Columns:
- Mass: 4 corner springs each sized for the tilt hit (2 E of capacity), then one side section (1.5 m/s). Both as Scout / Overseer, in grams, C.
- Size: at 15 mm of travel on the Scout tilt corner, C unless tagged.
- zeta: own damping ratio, E.

| # | Spring | J/g 1e5 | J/g one-off | Bottom 4 corners (g) | One side section (g) | Size at 15 mm | zeta | Buy / print | Src |
|---|---|---|---|---|---|---|---|---|---|
| 1 | Latex band, tension | 1.00 E | 3.0 E | 4.5 / 13.8 | 0.9 / 2.6 | 10 mm band at 150 % | 0.03-0.1 | buy (tubing, bungee) | 17, 18 |
| 2 | TPU 95A solid block, compression | 0.66 | 1.49 | 6.8 / 20.9 | 1.3 / 4.0 | 75 mm tall at 20 %, buckles | 0.05-0.11 | print | 13, M rule 34 |
| 3 | TPU 95A strap, tension | 0.62 | 1.94 | 7.4 / 22.5 | 1.4 / 4.3 | 60 mm long, 2 x 12.6 mm | 0.05-0.11 | print | 13 |
| 4 | TPU 95A honeycomb pad | 0.60 E | 0.91 P | 7.5 / 23.0 | 1.4 / 4.4 | 30 mm pad, 8.5 mm square (Overseer 14.8) | 0.1-0.2 | print | 16, 15 |
| 5 | Carbon strip leaf, tapered | 0.48 | 0.86 | 9.3 / 28.5 | 1.8 / 5.5 | t 1, L 45, root 45 mm (Overseer 137: 3 leaves) | 0.005-0.02 (0.05-0.15 rubbing) | buy strip | M rule 13-16 |
| 6 | 3 mm carbon rod, Euler (pinned, buckled) | 0.30 | 0.52 | 15.3 / 46.8 | 2.9 / 9.0 | 287 mm rod, 62 N plateau, 0.95 J a rod | 0.005-0.02 | on hand | 12 |
| 7 | GFRP / CFRP helical coil | 0.25 | 0.35 | 18.3 / 55.9 | 3.5 / 10.7 | like a coil, fatter wire E | 0.01-0.03 | hand-wound only | 10, 11 |
| 8 | Ti beta-C helical coil | 0.23 | 0.35 | 20.1 / 61.3 | 3.8 / 11.7 | 4 x (d 1.14, D 6.9), free 31.6 / solid 14.3 | 0.001-0.005 | custom | 9 |
| 9 | 3 mm carbon rod, cantilever or bow | 0.20 | 0.35 | 23.0 / 70.3 | 4.4 / 13.4 | 95 mm, 27 N, 5.5 rods | 0.005-0.02 | on hand | M rule 13 |
| 10 | Cr-Si helical coil | 0.15 | 0.21 | 31.0 / 94.5 | 5.9 / 18.1 | stock only d >= 1.6: too big for the Scout | 0.001-0.005 | buy | 1, 3 |
| 11 | Music wire helical coil | 0.14 | 0.22 | 32.1 / 98.0 | 6.1 / 18.7 | 4 x (d 0.95, D 5.7), free 36.1 / solid 18.8, guide pin | 0.001-0.005 | buy stock | 1, 3, 4-6 |
| 12 | 17-7 PH helical coil | 0.12 | 0.20 | 36.2 / 110.6 | 6.9 / 21.1 | 4 x (d 1.06, D 7.4), free 31.8 / solid 14.6 | 0.001-0.005 | buy | 3, 7 |
| 13 | Glass rod, cantilever or bow | 0.12 | 0.27 | 37.7 / 115.1 | 7.2 / 22.0 | longer than carbon E | 0.01-0.02 | buy | E |
| 14 | 302 stainless helical coil | 0.11 | 0.11 | 40.6 / 123.9 | 7.8 / 23.7 | as music wire, heavier | 0.001-0.005 | buy stock | 1, 6 |
| 15 | Music wire conical coil | 0.11 | 0.17 | 42.8 / 130.7 | 8.2 / 25.0 | solid 1-2 d (telescopes) E | 0.001-0.005 | buy | E |
| 16 | Sorbothane pad (damper) | 0.10 E | 0.15 E | 45.2 / 138.1 | 8.6 / 26.4 | stores little | about 0.4 | buy | 19 |
| 17 | Ti-6Al-4V helical coil | 0.08 E | 0.14 E | 56.8 / 173.3 | 10.8 / 33.1 | not a spring alloy | 0.001-0.005 | custom | E |
| 18 | Belleville disc stack | 0.05 E | 0.10 E | 87.8 / 268.1 | 16.8 / 51.2 | 0.2-0.5 mm a disc: 30-75 discs E | 0.02-0.1 stacked | buy | E |
| 19 | Crest-to-crest wave spring | 0.03 E | 0.06 E | 159 / 486 | 30 / 93 | shorter than a coil for the same load | 0.005-0.02 | buy | 21 |
| 20 | Printed PCTG / PETG coil | 0.03 | 0.04 | 180 / 549 | 34 / 105 | wire >= 2.0 mm, big | 0.02-0.04 | print | M rules 2, 7 |
| 21 | Printed PCTG / PETG flexure | 0.01 | 0.02 | 451 / 1376 | 86 / 263 | serpentine, very big | 0.02-0.04 | print | M rules 2, 7, 8 |

Notes:
- **Latex (1):** 1 J/g assumes 150 to 200 % strain for long life. Rubber-motor strip stores 12.3 J/g near break (P [17]). Bungee gear cords are replaced at about 5 years (P [18]), and latex ages in sun and ozone.
- **TPU (2 to 4):**
  - E 26 to 67 MPa, 40 used; linear to about 30 % (M rule 34).
  - Ultimaker TPU 95A yields at 8.6 MPa at 55 % (P [13]).
  - Honeycomb 0.91 J/g one-off and recovers after cycles (P [16]).
  - Graded honeycombs dissipate more energy a cycle and stiffen at impact rates (P [15]).
  - Filaflex 95A had the highest damping capacity of the TPEs tested (P [14], value in a figure only).
- **Carbon (5, 6, 9):**
  - Fatigue strain 0.75 % = 0.55 x the 1.3 to 1.5 % failure strain, the CFRP sustained-plus-cyclic factor (E from M rule 16).
  - Klaptocz measured 1.5 J in one 2 mm Euler rod (P [12]).
  - An Euler rod needs ends that rotate. Epoxied sockets make it fixed-fixed: 4 x the buckling load, and the moment goes into the node (M, cage research 1.1).
- **Composite coil (7):** the Audi / Sogefi GFRP car spring is 1.6 kg vs 2.7 kg of steel (P [10], 2014), so 1.69 x the steel coil per gram. That ratio applied to Cr-Si is E. Braided carbon coils are stiffer still (P [11]). None is sold in drone sizes.
- **Ti beta-C (8):**
  - Aged 1241 to 1620 MPa; production springs at 1241 to 1379 MPa (P [9]).
  - Springs ran 1e6 cycles at 818 MPa max (P [9]).
  - G about 40 GPa is E (P only gives G < 41.4 GPa for a sister alloy).

## 3. Shortlist (8) and why the others were dropped

Shortlist, in the JSON's `shortlist`:
1. **TPU 95A strap (tension).** Printable "strip", 0.62 J/g, all axes if prestressed, some damping. Needs a lever, a wrap round a pin, or a hanging layout so that the stroke stretches it.
2. **TPU 95A honeycomb pad.** The best pick (section 0). Measured, progressive, self-damping, about 30 mm tall for 15 mm of travel.
3. **Latex band.** The lightest of all. Buyable, rises in force, ages: a replaceable consumable.
4. **Tapered carbon strip leaf.** Lightest stiff spring, no creep, guides the section too. Needs a printed clamp, and damping added.
5. **3 mm rod as an Euler spring.** On hand, flat force plateau (the least peak force a joule), stiff until it buckles, so no sag under weight. Needs long rods (287 mm for 15 mm at 0.75 %, C) and pinned ends.
6. **3 mm rod as a cantilever or bow.** On hand, the simplest flexure leg (95 mm, about 5.5 rods a Scout corner), no moving joints.
7. **Ti beta-C coil.** The best coil per gram, but custom only.
8. **Music wire coil.** The best buyable coil. Stock parts from Lee Spring check out against the model (section 4).

Dropped:
- **Solid TPU block:** 75 mm tall for 15 mm at 20 % and buckles. The honeycomb does the same job in 30 mm.
- **Cr-Si:** stocked only from d 1.6 mm, too big for Scout loads.
- **17-7 PH and 302 stainless:** heavier than music wire with no gain indoors.
- **Glass rod:** 0.6 x carbon per gram.
- **Composite coil:** no drone-size supply.
- **Conical:** the geometry costs about 25 % (E). It is worth it only where solid height matters.
- **Sorbothane:** a damper, not a spring. Kept as a damping option in section 5.
- **Ti-6Al-4V:** not a spring alloy.
- **Belleville and wave springs:** 5 to 30 x heavier for this travel.
- **Printed PETG / PCTG coils and flexures:** 10 to 50 x heavier than TPU. PETG also creeps above 10 MPa sustained (M rule 8).

## 4. The best coil design

Rules, all C from [1][7][8] unless tagged:
1. **Smallest wire, several springs in parallel.** Sut rises as d falls (d^-0.145 for music wire), so four small springs weigh less than one big one. The optimiser picked four in parallel at C 6 to 7 every time (C).
2. **Index C 6 to 8.** A lower C wastes stress on the Wahl factor (Kw 1.25 at C 6). A higher C needs more coils and buckles sooner.
3. **Many active coils** (10 to 20). The two dead end coils are a smaller share of the mass.
4. **Preset (set removal) and shot peen.** Allowable stress +20 to 30 % (P [8]), so energy per gram +44 to 69 % (C: energy goes with stress squared).
5. **Guide.** Unguided coils with fixed ends are stable while free length / D < 5.26 (P, Shigley). The Scout corner coil is at 6.3, so it needs a pin or a tube. A 3 mm carbon rod through the coil is the guide.
6. **Damping.** A metal coil has zeta 0.001 to 0.005 (E) and will bounce. Add a TPU bump stop, a TPU core rubbing the coil, or a friction bushing (section 5).

Example designs at 1e5 cycles, music wire, all C:

| Case | Springs | d (mm) | D (mm) | Na | Free / solid (mm) | Rate | Set mass |
|---|---|---|---|---|---|---|---|
| Scout tilt corner, 15 mm | 4 | 0.95 | 5.7 | 17.8 | 36.1 / 18.8 | 10.0 N/mm | 7.9 g |
| Overseer tilt corner, 15 mm | 4 | 1.73 | 10.4 | 10.7 | 39.2 / 21.9 | 30.7 N/mm | 30.6 g |
| Scout side section, 15 mm | 4 | 0.88 | 6.1 | 13.6 | 30.9 / 13.7 | 7.7 N/mm | 5.7 g |
| Overseer side section, 15 mm | 4 | 1.50 | 9.0 | 12.1 | 38.3 / 21.1 | 23.5 N/mm | 22.0 g |

Ti beta-C for the same cases: Scout tilt 5.4 g, Overseer tilt 18.1 g, Scout side 4.0 g, Overseer side 13.5 g (C).

Stock check: three Lee Spring parts (P [4][5][6]; mass and energy C from the listed geometry).

| Part | Material | OD x wire (mm) | Rate | Travel to solid | Mass (C) | J/g to solid | J/g at 1e5 | Price, 1 off |
|---|---|---|---|---|---|---|---|---|
| LC 042D 18 M | music wire | 7.62 x 1.07 | 2.28 N/mm | 31.9 mm | 3.3 g | 0.35 | 0.14 | $8.31 |
| LC 038C 05 M | music wire | 6.10 x 0.97 | 11.2 N/mm | 6.6 mm | 0.7 g | 0.32 | 0.11 | $8.04 |
| LC 063G 01 S | stainless | 12.19 x 1.60 | 18.2 N/mm | 5.1 mm | 2.4 g | 0.11 | 0.06 | $8.31 |

The music wire parts land on the model's 0.14 J/g, which confirms the coil rows. Stock coils run to solid at about 57 to 60 % of Sut. Used to solid for 1e5 landings, they would need to stop at about 60 % of the travel to solid (C).

## 5. Damping, near weightless

Target zeta 0.2 to 0.4 (Spark's brief).

Bounce height from 30 cm is e² x 30 cm, with e = exp(-zeta π / sqrt(1 - zeta²)) (C, thrust ignored):

| zeta | Bounce height |
|---|---|
| 0.1 | 16 cm |
| 0.2 | 8.3 cm |
| 0.3 | 4.2 cm |
| 0.4 | 1.9 cm |

Flyability's cage patent asks for zeta > 0.3, preferably 0.4 to 0.6 (P [30]).

| Source of damping | zeta | Added mass | Note |
|---|---|---|---|
| Spring's own hysteresis: metal coil | 0.001-0.005 E | 0 | bounces |
| Carbon rod or leaf | 0.005-0.02 E | 0 | bounces |
| Two carbon leaves rubbing (leaf-spring pack) | 0.05-0.15 E | 0 | wear |
| TPU 95A solid or strap | 0.05-0.11 E | 0 | own hysteresis |
| TPU 95A honeycomb near densification | 0.1-0.2 E | 0 | P [15][16] qualitative |
| TPU bump stop in series with a coil or rod | 0.1-0.2 E | 0.5-2 g | also caps peak force (M materials fuse idea) |
| Friction: rod in a bushing with an O-ring or TPU sleeve | set by squeeze | about 1 g | Coulomb friction parks the section off-centre unless it stays under the spring's force at rest (E) |
| Friction ring spring (Ringfeder) | 0.17 C from "up to 2/3 absorbed" P [20] | heavy at small size E | |
| Wire rope isolator | 0.21-0.43 loaded, 0.05-0.09 unloaded | P [22] | smallest catalog part 370 g (P, `suspension_layouts.md`) |
| Sorbothane | about 0.4 E (absorbs up to 94.7 % P [19]) | a few g | -29 to 72 C (P [19]) |
| RC oil shock (1/18 crawler) | tunable | 6 g each (P [23]) | |

Pick (E): the TPU honeycomb pad alone may reach 0.2. With a coil or carbon spring, put a TPU pad in series as the bump stop, which gives damping and a peak-force cap for under 2 g.

## 6. Real products and builds

| Build | Spring and damper | Numbers | Src |
|---|---|---|---|
| Tarot TL8X027 retract-style legs | rubber shock parts, no spring travel | 175 g | P [25] |
| HobbyKing crab-leg gear | rubber tube grommets and skid end caps | 220 g | P [26] |
| Lynxmotion soft landing kit | legs that bend; slightly heavier than stock; a reviewer broke one on the first flight | | P [27] |
| INJORA 53 mm crawler shocks | oil, alloy body, 43 mm spring | 6 g each, 13.5 mm travel | P [23] |
| Liu and Karydis 2020 quad | a 1/18 RC car shock in a prismatic joint on each arm | 1.419 kg; recovered after wall hits up to 2.58 m/s | P [24] |
| Bell skid gear, US 3,716,208 (1973) | elastic cross tubes are bouncy; adds a liquid spring, then plastic yield of the tube for crashes | about 80 % efficient | P [28] |
| Spring-steel aircraft legs (Bingelis 1979) | the leg is the spring; shot peen for fatigue; heavy at full scale; too flexible risks prop strikes | | P [29] |
| Piper-type bungee gear | rubber shock cord rings, replaced near 5 years | | P [18] |
| Audi / Sogefi GFRP coil (2014) | glass / epoxy coil | 40 to 70 % lighter than steel | P [10] |
| Flyability Elios 2 and 3 | carbon cage, soft coating, modular parts, thermoplastic-elastomer suspensions | 100 hits at < 2 m/s frontal with no damage (Elios 3) | P [31] |
| Flyability cage patent | compression vs shear compliance 2 to 5x; zeta 0.4 to 0.6; 1 to 10 J on 100 to 500 mm cages | K = 50 N/mm on a 200 mm radius cage | P [30] |
| Klaptocz Euler cage (2013) | 24 pinned 2 mm rods in 8 tetrahedra | 40 g on a 282 g robot, 1.5 J a rod | P [12] |
| CogniFly (2022) | carbon rods in TPU 95A joints | 7 m/s drops with no damage | P [32] |

## 7. Buy or print, life, temperature, creep, cost

| Spring | Buy / print | Life at 1e5 | Temperature | Creep / set | Cost a drone (E) |
|---|---|---|---|---|---|
| TPU 95A | print | E from P: honeycomb recovers after cycles | soft when hot (the rule for TPU near motors) | compression set 30-55 % at 70 C (P [33], ester TPU grades), low at our 0.03 MPa static (C: weight over 4 pads) | < $1 of filament |
| Latex | buy | 1e4-1e5 at 150-200 % E | ages in UV and ozone | creeps under preload E | $5-10 a length |
| Carbon strip / 3 mm rod | strip buy, rod on hand | fatigue strain 0.75 % E | fine to resin Tg | none E | $5-15 a strip, rod on hand |
| Music wire coil | buy stock | 36-42 % Sut at 1e5 | to 120 C (250 F, P [3]) | sets if run to solid | $8 each at 1-19, $0.6-1.5 at 100+ (P [4]); 4-16 coils: $32-130 at 1 off |
| Ti beta-C coil | custom | | | | 10-30 x steel, hundreds of $ a small batch E |
| RC oil shocks | buy | | | | about $31 a set (P [23]; per shock or for 4 is unclear on the page) |

Nothing was bought.

## 8. Sources

1. Shigley's Mechanical Engineering Design, ch. 10: static allowables as a share of Sut, via amesweb's table. https://amesweb.info/MechanicalSprings/Tables/AllowableTorsionalStressesHelicalCompressionSpringsStaticLoads.aspx
2. Cambridge DAN, spring fatigue (Sus/Sut, Ses at 1e7 for music wire 0.15). https://www-mdp.eng.cam.ac.uk/web/library/enginfo/textbooks_dvd_only/DAN/springs/fatigue/fatigue.html
3. Lee Spring, spring materials (Sut ranges, G, E, max temperature). https://leespring.com/spring-materials
4. Lee Spring LC 042D 18 M. https://www.leespring.com/product/compression-spring-lc042d18m-music-wire
5. Lee Spring LC 038C 05 M. https://www.leespring.com/product/compression-spring-lc038c05m-music-wire
6. Lee Spring LC 063G 01 S. https://www.leespring.com/product/compression-spring-lc063g01s-stainless-steel
7. Autodesk Inventor spring help: allowable torsion stresses for music wire, Cr-Si, 17-7 PH by wire size (2026). https://help.autodesk.com/cloudhelp/2026/ENU/Inventor-Help/files/GUID-2504979C-11F3-4886-A9C1-C6E28F2E438D.htm
8. Associated Spring handbook, endurance limits: +20 to 30 % for preset and shot-peened springs. https://online.flippingbook.com/view/954192180/344/
9. Boyer, Bajoraitis, Greenwood, Mild, "Ti-3Al-8V-6Cr-4Mo-4Zr wire for spring applications", 1984. https://www.shotpeener.com/library/pdf/1983051.pdf
10. SAE / Mobility Engineering, Audi A6 GFRP coil springs (Sogefi), Dec 2014. https://www.mobilityengineeringtech.com/component/content/article/41721-sae-ma-00899
11. Chen et al., "Understanding the static performance of composite helical springs", Composites A 2024. https://researchnow.flinders.edu.au/en/publications/understanding-the-static-performance-of-composite-helical-springs/
12. Klaptocz et al., "Euler Spring Collision Protection for Flying Robots", IROS 2013. https://infoscience.epfl.ch/record/187769/files/cage-IROS.pdf?version=1
13. Ultimaker TPU 95A technical data sheet. https://www.utwente.nl/en/rpl/Data%20sheets/Ultimaker%203/TPU%2095A.pdf
14. León-Calero et al., 3D printing of thermoplastic elastomers, damping capacity, Polymers 2021. https://pmc.ncbi.nlm.nih.gov/articles/PMC8540301
15. Bates, Farrow, Trask, graded TPU honeycombs in compression and impact, Materials and Design 2019. https://research-information.bris.ac.uk/ws/files/183973872/1_s2.0_S0264127518308256_main.pdf
16. Bustihan et al., "Reusable 3D-printed TPU honeycombs for mechanical energy absorption", Polymers 2025 (cited by cage research [39]). https://pmc.ncbi.nlm.nih.gov/articles/PMC12656569/
17. Slusarczyk, "Testing rubber for strength", Model Aviation, July 2017. https://www.modelaviation.com/node/1626
18. Univair, shock cords (AC 43.13-1B: replace near 5 years). https://www.univair.com/content/Shock-Cords.pdf
19. Sorbothane, material properties. https://www.sorbothane.com/technical-data/material-properties/
20. Kren, "Friction springs put a damper on things", Machine Design, 2003. https://www.machinedesign.com/archive/friction-springs-put-damper-things
21. Butterman, "Wave springs have sprung", ASME, 2016. https://www.asme.org/topics-resources/content/wave-springs-have-sprung
22. Tapia-González and Ledezma-Ramírez, wire rope isolator damping, J. Low Freq. Noise Vib. Active Control 2017. https://core.ac.uk/download/288471321.pdf
23. INJORA 53 mm 6 g shocks for 1/18 crawlers. https://toytooth.com/products/injora-53mm-6g-each-shocks-absorber-oil-threaded-damper-for-trx4m-trx4mt-1-18-rc-crawler-upgradered
24. Liu and Karydis, "Toward impact-resilient quadrotor design...", 2020. https://ar5iv.labs.arxiv.org/html/2011.02061
25. Tarot TL8X027 landing gear (reseller page). https://zbotic.in/product/tarot-landing-gear-carbon-fiber-shock-landing-gear-metal-reinforced-25-to-16mm-tl8x027/
26. HobbyKing shock-resistant crab-leg landing gear. https://hobbyking.com/en_us/shock-resistant-crab-leg-deluxe-landing-gear-set-black.html
27. Lynxmotion V-Tail soft landing kit. https://www.robotshop.com/products/lynxmotion-vtail-400-500-soft-landing-kit
28. US 3,716,208, "Energy absorbing landing gear", Textron, 1973. https://patents.google.com/patent/US3716208
29. Bingelis, "Spring steel landing gears", EAA Sport Aviation, May 1979. https://www.eaa.org/eaa/aircraft-building/BuilderResources/while-youre-building/building-articles/landing-gear-wheels-and-brakes/spring-steel-landing-gears
30. US 11,661,188, "Unmanned aerial vehicle and protective outer cage therefor" (Flyability listing; read for cage research). https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11661188
31. Flyability Elios 3 technical specifications, 2022 (cage research [17]). https://nexxis.com/wp-content/uploads/sites/3/2022/06/20220519_E3_Tech_Spec_web_version.pdf
32. de Azambuja et al., CogniFly, 2022 (cage research [11]). https://ar5iv.arxiv.org/html/2107.11090
33. Covestro, mechanical properties of TPU (compression set). https://solutions.covestro.com/it/highlights/articles/theme/product-technology/mechanical-properties-tpu

Repo (M):
- `duet/research/materials_and_joints.md`: rules 2, 7, 8, 13 to 16, 34.
- `duet/research/cage_and_crash.md`: rules 13, 14, 21; sections 1.1, 1.8, 1.11.
- `duet/LANDING_MODEL.md`.
- The V2 frame jsons used for m_eff.

Could not open:
- compositesworld (Sogefi coil);
- BASF Elastollan pdf;
- materialdatacenter (robots);
- a USQ pultruded fatigue pdf (URL too long);
- the ITU and Philadelphia Shigley slides (tables as images).
